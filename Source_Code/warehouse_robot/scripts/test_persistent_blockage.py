import math
import time

from enum import Enum, auto
from collections import deque

import rclpy

from test_localized_delivery import LocalizedDelivery
from test_delivery import State
from test_navigation import package, wrap
from test_blockage import move_forklift

from warehouse_robot.blockage_detector import (
    BlockageDetector
)

from warehouse_robot.safe_route_planner import (
    SafeRoutePlanner
)

from warehouse_robot.astar_planner import corners


class RecoveryState(Enum):

    WAIT = auto()
    REPLAN = auto()


class RecoveryDelivery(LocalizedDelivery):

    def __init__(self):

        super().__init__('B')

        self.mission_limit = 90.0
        self.wait_limit = 5.0

        self.detector = BlockageDetector()

        self.safe_planner = SafeRoutePlanner(
            package / 'config/warehouse_layout.json',
            clearance=0.40
        )

        entrances = self.planner.layout['entrances']

        self.north = tuple(entrances['north'])
        self.south = tuple(entrances['south'])

        self.wait_count = 0
        self.wait_duration = 0.0
        self.wait_max_displacement = 0.0

        self.replan_count = 0
        self.recovery_backups = 0

        self.blocked_segments = []
        self.original_distance = 0.0
        self.alternative_waypoints = []

        self.last_pickup_scan = None
        self.pickup_scan_buffer = deque(maxlen=20)
        self.last_pickup_check_wall = None
        self.pickup_scans_checked = 0

    def inspect_route(self, goal):

        return self.detector.inspect(
            self.points,
            self.pose,
            goal
        )

    def scan_callback(self, msg):

        super().scan_callback(msg)

        # Retain the scan and its actual timestamp.
        self.pickup_scan_buffer.append(
            (
                self.stamp_seconds(msg),
                tuple(self.points)
            )
        )

    def check_sensors(self):

        super().check_sensors()

        if self.state != State.NAVIGATE_TO_PICKUP:
            return

        now = time.monotonic()

        if self.last_pickup_check_wall is None:
            self.last_pickup_check_wall = now

        selected = None

        # Find the newest scan with matching odometry.
        for stamp, points in reversed(
            self.pickup_scan_buffer
        ):

            if (
                self.last_pickup_scan is not None
                and stamp <= self.last_pickup_scan
            ):
                continue

            if not points:
                continue

            if not self.odom_history:
                continue

            age = self.odom_history[-1][0] - stamp

            if age > 0.35:
                continue

            raw = self.odometry_at(stamp)

            if raw is not None:

                selected = (stamp, points, raw)
                break

        if selected is None:

            if now - self.last_pickup_check_wall > 1.0:

                self.stop()

                raise RuntimeError(
                    'No synchronized blockage measurement'
                )

            return

        stamp, points, raw = selected

        # Use the map pose at the scan timestamp.
        pose = self.corrected_pose(raw)

        self.last_pickup_scan = stamp
        self.last_pickup_check_wall = now
        self.pickup_scans_checked += 1

        result = self.detector.inspect(
            points,
            pose,
            self.pickup
        )

        if (
            self.pickup_scans_checked == 1
            or self.pickup_scans_checked % 20 == 0
            or result['blocked']
        ):

            print(
                f'[BLOCKAGE] Synchronized scan'
                f' | Obstacle: {result["nearest"]:.3f} m'
                f' | Goal: {result["remaining"]:.3f} m'
                f' | Blocked: {result["blocked"]}'
            )

        if result['blocked']:

            self.stop()

            print('\n[BLOCKAGE DIAGNOSTIC]')
            print(f'Scan timestamp: {stamp}')
            print(f'Synchronized pose: {pose}')
            print(f'Latest map pose: {self.pose}')
            print(f'Detector result: {result}')

            x, y, yaw = pose

            c = math.cos(yaw)
            s = math.sin(yaw)

            direction = 1 if self.pickup[1] >= y else -1

            for px, py in points:

                wx = x + c*px - s*py
                wy = y + s*px + c*py

                ahead = direction * (wy-y)

                if (
                    abs(wx) <= self.detector.half_width
                    and 0.0 <= wy <= 5.5
                    and 0 < ahead <= result['limit']
                ):

                    print(
                        f'Blocking point: '
                        f'({wx:.3f}, {wy:.3f})'
                    )

            raise RuntimeError(
                'Pickup route unexpectedly blocked'
            )

    def wait_for_clearance(self, goal):

        self.stop()
        self.check_sensors()

        result = self.inspect_route(goal)

        if not result['blocked']:
            return True, result

        print(
            f'\n[BLOCKAGE] Preferred route obstructed'
            f' | Obstacle: {result["nearest"]:.3f} m'
            f' | Goal: {result["remaining"]:.3f} m'
        )

        self.wait_count += 1

        self.transition(RecoveryState.WAIT)

        started = self.sim_time
        initial_position = self.pose[:2]

        deadline = time.monotonic() + 30.0

        previous_scan = self.last_scan
        clear_scans = 0
        last_print = -1.0

        while rclpy.ok():

            self.command()

            rclpy.spin_once(
                self, timeout_sec=0.05
            )

            self.check_sensors()

            elapsed = self.sim_time - started

            displacement = math.dist(
                self.pose[:2],
                initial_position
            )

            self.wait_max_displacement = max(
                self.wait_max_displacement,
                displacement
            )

            if displacement > 0.10:

                raise RuntimeError(
                    'Robot displaced during WAIT'
                )

            if time.monotonic() > deadline:

                raise RuntimeError(
                    'WAIT wall-clock timeout'
                )

            if self.last_scan != previous_scan:

                previous_scan = self.last_scan

                result = self.inspect_route(goal)

                if result['blocked']:

                    clear_scans = 0

                else:

                    clear_scans += 1

            if elapsed - last_print >= 1.0:

                print(
                    f'[WAIT] Elapsed: {elapsed:.2f} s'
                    f' | Blocked: {result["blocked"]}'
                    f' | Clear scans: {clear_scans}/3'
                )

                last_print = elapsed

            if clear_scans >= 3:

                self.wait_duration = elapsed

                print('[WAIT] Route clearance confirmed')

                return True, result

            if elapsed >= self.wait_limit:

                self.wait_duration = elapsed

                if not result['blocked']:

                    raise RuntimeError(
                        'Route clearance uncertain'
                    )

                print(
                    '[WAIT] Persistent blockage confirmed'
                )

                return False, result

        raise RuntimeError('WAIT interrupted')

    def update_blocked_segments(self, north_result):

        # Infer the observed obstacle surface using
        # LiDAR and the corrected robot position.
        #
        # Conservatively close the remaining aisle
        # segment beyond the observed obstruction.

        if not math.isfinite(north_result['nearest']):

            raise RuntimeError(
                'Invalid obstacle distance'
            )

        obstacle_y = (
            self.pose[1]
            + north_result['nearest']
        )

        north_segment = (
            obstacle_y - 0.05,
            self.north[1]
        )

        self.blocked_segments = [north_segment]

        print(
            f'[MAP] Detected obstacle surface: '
            f'y = {obstacle_y:.3f} m'
        )

        # Check that the reverse escape route
        # is also available.

        south_result = self.inspect_route(self.south)

        if south_result['blocked']:

            obstacle_y = (
                self.pose[1]
                - south_result['nearest']
            )

            self.blocked_segments.append(
                (
                    self.south[1],
                    obstacle_y + 0.05
                )
            )

            print('[MAP] South escape route blocked')

        print(
            '[MAP] Closed aisle segments:',
            self.blocked_segments
        )

    def follow_route(self, waypoints, aligned_first=False):

        self.transition(State.NAVIGATE_TO_STATION)

        for index, waypoint in enumerate(waypoints):

            self.check_sensors()

            print(
                f'Delivery waypoint: {waypoint}'
            )

            if index == 0 and aligned_first:

                if abs(wrap(
                    self.pose[2] - math.pi/2
                )) > 0.12:

                    raise RuntimeError(
                        'Unsafe aisle heading'
                    )

                self.navigate(
                    waypoint,
                    aligned=True
                )

            else:

                self.check_turn_clearance()

                self.navigate(waypoint)

            self.verify_goal(waypoint)

    def execute_delivery(self):

        self.mission_start = self.sim_time

        self.transition(State.IDLE)

        print('Delivery request: Station B')

        pickup_path = self.planner.plan(
            self.start,
            self.pickup
        )

        preferred_path = self.safe_planner.plan(
            self.pickup,
            self.station
        )

        if not pickup_path or not preferred_path:

            raise RuntimeError(
                'Initial route unavailable'
            )

        pickup_distance = self.planner.length(
            pickup_path
        )

        self.original_distance = (
            pickup_distance
            + self.safe_planner.length(
                preferred_path
            )
        )

        self.planned_distance = self.original_distance

        print(
            'Preferred pickup route:',
            corners(pickup_path)
        )

        print(
            'Preferred delivery route:',
            corners(preferred_path)
        )

        print(
            f'Original planned distance: '
            f'{self.original_distance:.2f} m'
        )

        # Travel to the pickup location.

        self.transition(State.NAVIGATE_TO_PICKUP)

        self.check_turn_clearance()

        for waypoint in corners(pickup_path)[1:]:

            self.navigate(waypoint)

        self.pickup_error = self.verify_goal(
            self.pickup
        )

        # Physically collect the payload.

        self.transition(State.LOAD)

        self.loading_time = self.stationary_wait(
            2.0, self.pickup
        )

        self.loaded = True

        self.verify_goal(self.pickup)

        print('Physical loading complete')

        # Determine whether the preferred north
        # route is blocked.

        clear, result = self.wait_for_clearance(
            self.north
        )

        if clear:

            print('[RECOVERY] Preferred route available')

            self.backup_required = False

            self.follow_route(
                corners(preferred_path)[1:],
                aligned_first=True
            )

        else:

            self.update_blocked_segments(result)

            # Calculate a feasibility preview before
            # committing to a reverse maneuver.

            preview = self.safe_planner.plan(
                self.pose[:2],
                self.station,
                blocked_segments=self.blocked_segments
            )

            if not preview:

                raise RuntimeError(
                    'No safe alternative route available'
                )

            preview_waypoints = corners(preview)

            print(
                '[RECOVERY] Feasible alternative:',
                preview_waypoints
            )

            if (
                len(preview_waypoints) < 2
                or preview_waypoints[1] != self.south
            ):

                raise RuntimeError(
                    'Alternative lacks safe reverse exit'
                )

            # Reverse without rotating inside
            # the narrow aisle.

            self.backup_required = True

            self.transition(State.BACKUP)

            self.recovery_backups += 1

            self.reverse_to(self.south)

            self.backup_error = self.verify_goal(
                self.south
            )

            self.stop()

            # Replan from the corrected pose after
            # reaching the safe cross aisle.

            self.transition(RecoveryState.REPLAN)

            self.check_sensors()

            alternative = self.safe_planner.plan(
                self.pose[:2],
                self.station,
                blocked_segments=self.blocked_segments
            )

            if not alternative:

                raise RuntimeError(
                    'Replanning failed after backup'
                )

            self.replan_count += 1

            self.alternative_waypoints = corners(
                alternative
            )

            reverse_distance = (
                self.safe_planner.length(preview)
                - self.safe_planner.length(alternative)
            )

            self.planned_distance = (
                pickup_distance
                + reverse_distance
                + self.safe_planner.length(alternative)
            )

            print(
                '[REPLAN] Alternative route:',
                self.alternative_waypoints
            )

            print(
                f'[REPLAN] Revised mission distance: '
                f'{self.planned_distance:.2f} m'
            )

            # Follow the newly computed route.

            self.follow_route(
                self.alternative_waypoints[1:]
            )

        # Complete physical unloading.

        self.delivery_error = self.verify_goal(
            self.station
        )

        self.transition(State.UNLOAD)

        self.unloading_time = self.stationary_wait(
            2.0, self.station
        )

        self.loaded = False

        if self.payload_state != 'detached':

            raise RuntimeError(
                'Physical unloading not confirmed'
            )

        self.transition(State.COMPLETE)

        self.stop()

        self.print_results()

    def print_recovery_results(self):

        print('\n' + '=' * 55)
        print('PERSISTENT BLOCKAGE RECOVERY RESULTS')
        print('=' * 55)

        print(f'WAIT activations: {self.wait_count}')

        print(
            f'Total waiting time: '
            f'{self.wait_duration:.2f} s'
        )

        print(
            f'Maximum estimated WAIT displacement: '
            f'{self.wait_max_displacement:.3f} m'
        )

        print(
            f'Recovery backups: '
            f'{self.recovery_backups}'
        )

        print(f'Replans: {self.replan_count}')

        print(
            f'Original planned distance: '
            f'{self.original_distance:.2f} m'
        )

        print(
            f'Revised planned distance: '
            f'{self.planned_distance:.2f} m'
        )

        print(
            'Detected blocked segments:',
            self.blocked_segments
        )

        print(
            'Alternative waypoints:',
            self.alternative_waypoints
        )

        print(
            f'Total simulation time: '
            f'{self.sim_time-self.mission_start:.2f} s'
        )

        print(f'Final FSM state: {self.state.name}')
        print(f'Final payload state: {self.payload_state}')

        success = (
            self.wait_count == 1
            and self.wait_duration >= self.wait_limit
            and self.wait_max_displacement <= 0.10
            and self.recovery_backups == 1
            and self.replan_count == 1
            and self.state == State.COMPLETE
            and self.payload_state == 'detached'
            and not self.loaded
            and self.delivery_error <= 0.25
            and self.sim_time-self.mission_start
                < self.mission_limit
        )

        print(
            'RECOVERY TEST RESULT:',
            'PASS' if success else 'FAIL'
        )

        return success


def main():

    print('Preparing persistent blockage scenario...')

    # Experimental setup only.
    # These coordinates are not passed to the planner.

    move_forklift(0.0, 4.50)

    rclpy.init()

    node = RecoveryDelivery()
    success = False

    try:

        print(
            'Waiting for sensors, localization '
            'and payload bridge...'
        )

        deadline = time.monotonic() + 20.0

        while rclpy.ok() and (
            node.pose is None
            or not node.points
            or node.sim_time is None
            or node.match_count == 0
            or node.pub.get_subscription_count() == 0
            or node.attach_pub.get_subscription_count() == 0
            or node.detach_pub.get_subscription_count() == 0
            or node.count_publishers('/payload/state') == 0
        ):

            if time.monotonic() > deadline:

                raise RuntimeError(
                    'Initialization timeout'
                )

            rclpy.spin_once(
                node, timeout_sec=0.1
            )

        node.stop()
        node.check_sensors()

        if math.dist(
            node.pose[:2], node.start
        ) > 0.10:

            raise RuntimeError(
                'Restart Gazebo before testing'
            )

        node.execute_delivery()

        success = node.print_recovery_results()

    except (RuntimeError, KeyboardInterrupt) as exc:

        node.stop()

        node.transition(State.FAILED)

        print(f'RECOVERY TEST RESULT: FAIL - {exc}')

    finally:

        if rclpy.ok():
            node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
