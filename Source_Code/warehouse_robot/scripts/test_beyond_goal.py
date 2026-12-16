import math
import time
from collections import deque

import rclpy

from test_localized_delivery import LocalizedDelivery
from test_delivery import State
from test_blockage import move_forklift

from warehouse_robot.blockage_detector import (
    BlockageDetector
)


class BeyondGoalDelivery(LocalizedDelivery):

    def __init__(self):

        super().__init__('C')

        self.detector = BlockageDetector()

        # Use the robust scan matching settings of the final controllers.
        self.matcher.trim_fraction = 0.20
        self.matcher.min_inlier_fraction = 0.75
        self.matcher.inlier_tolerance = 0.12

        self.pickup_scan_buffer = deque(maxlen=20)
        self.last_pickup_check_wall = None

        self.last_inspected_scan = None
        self.inspected_scans = 0
        self.beyond_goal_scans = 0
        self.blocked_scans = 0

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
                self.last_inspected_scan is not None
                and stamp <= self.last_inspected_scan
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

        self.last_inspected_scan = stamp
        self.last_pickup_check_wall = now
        self.inspected_scans += 1

        result = self.detector.inspect(
            points,
            pose,
            self.pickup
        )

        if result['blocked']:

            self.blocked_scans += 1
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
                'Unexpected blockage before pickup'
            )

        if (
            math.isfinite(result['nearest'])
            and result['nearest'] > result['limit']
            and result['aisle_points'] >= 3
        ):

            self.beyond_goal_scans += 1

            if (
                self.beyond_goal_scans == 1
                or self.beyond_goal_scans % 10 == 0
            ):

                print(
                    f'[BLOCKAGE] Obstacle beyond goal'
                    f' | Distance: '
                    f'{result["nearest"]:.3f} m'
                    f' | Goal: '
                    f'{result["remaining"]:.3f} m'
                    f' | Route clear'
                )

    def print_blockage_results(self):

        print('\n' + '=' * 55)
        print('BEYOND-GOAL BLOCKAGE TEST RESULTS')
        print('=' * 55)

        print(
            f'Inspected LiDAR scans: '
            f'{self.inspected_scans}'
        )

        print(
            f'Scans detecting obstacle beyond goal: '
            f'{self.beyond_goal_scans}'
        )

        print(f'Blocked scans: {self.blocked_scans}')
        print('WAIT activations: 0')
        print('Replans: 0')

        print(
            f'Total simulation time: '
            f'{self.sim_time-self.mission_start:.2f} s'
        )

        print(f'Final FSM state: {self.state.name}')
        print(f'Final payload state: {self.payload_state}')

        success = (
            self.beyond_goal_scans > 0
            and self.blocked_scans == 0
            and self.state == State.COMPLETE
            and self.payload_state == 'detached'
            and not self.loaded
        )

        print(
            'BEYOND-GOAL TEST RESULT:',
            'PASS' if success else 'FAIL'
        )

        return success


def main():

    print('Preparing beyond-goal blockage scenario...')

    move_forklift(0.0, 4.50)

    rclpy.init()

    node = BeyondGoalDelivery()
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

        success = node.print_blockage_results()

    except (RuntimeError, KeyboardInterrupt) as exc:

        node.transition(State.FAILED)

        print(f'BEYOND-GOAL TEST RESULT: FAIL - {exc}')

    finally:

        if rclpy.ok():
            node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
