import argparse
import math
import time

import rclpy

from test_dynamic_delivery import DynamicDelivery
from test_delivery import State
from test_navigation import wrap

from warehouse_robot.astar_planner import corners


class MultiStationDelivery(DynamicDelivery):

    def __init__(self, station_name):

        super().__init__()

        self.station_name = station_name

        self.station = self.planner.layout[
            'locations'
        ][f'station_{station_name.lower()}']

        self.backup_required = (
            station_name in ('A', 'C')
        )

    def front_blocked(self):

        limit = 0.50 if self.loaded else 0.45

        return any(
            0.0 < x <= limit
            and abs(y) <= 0.30
            for x, y in self.points
        )

    def rear_blocked(self):

        limit = 0.50 if self.loaded else 0.45

        return any(
            -limit <= x < -0.05
            and abs(y) <= 0.30
            for x, y in self.points
        )

    def make_route(self):

        if self.station_name == 'A':

            anchors = [
                self.pickup,
                self.start,
                (-2.75, 0.0),
                self.station
            ]

        elif self.station_name == 'B':

            anchors = [
                self.pickup,
                (0.0, 5.50),
                self.station
            ]

        else:

            anchors = [
                self.pickup,
                self.start,
                self.station
            ]

        route = []

        for a, b in zip(
            anchors, anchors[1:]
        ):

            segment = self.loaded_planner.plan(a, b)

            if not segment:
                raise RuntimeError(
                    f'No route from {a} to {b}'
                )

            segment_corners = corners(segment)

            if segment_corners != [
                tuple(a), tuple(b)
            ]:

                raise RuntimeError(
                    'Unexpected segment geometry'
                )

            route.extend(
                segment if not route
                else segment[1:]
            )

        return route

    def check_turn_clearance(self):

        x, y, _ = self.pose

        aisle = self.planner.layout['narrow_aisle']

        if (
            aisle['xmin'] - 0.40
            <= x <= aisle['xmax'] + 0.40

            and aisle['ymin'] - 0.40
            <= y <= aisle['ymax'] + 0.40
        ):

            raise RuntimeError(
                'Turning prohibited inside aisle'
            )

        clearance = 0.40 if self.loaded else 0.32

        if any(
            math.hypot(px, py) <= clearance
            for px, py in self.points
        ):

            raise RuntimeError(
                'Insufficient turning clearance'
            )

    def execute_delivery(self):

        self.mission_start = self.sim_time

        self.transition(State.IDLE)

        print(
            f'Delivery request: Station '
            f'{self.station_name}'
        )

        pickup_path = self.planner.plan(
            self.start, self.pickup
        )

        if not pickup_path:
            raise RuntimeError(
                'Pickup route unavailable'
            )

        delivery_path = self.make_route()

        pickup_waypoints = corners(pickup_path)
        delivery_waypoints = corners(delivery_path)

        self.planned_distance = (
            self.planner.length(pickup_path)
            + self.loaded_planner.length(delivery_path)
        )

        print('Pickup route:', pickup_waypoints)
        print('Delivery route:', delivery_waypoints)

        print(
            f'Planned mission distance: '
            f'{self.planned_distance:.2f} m'
        )

        # Navigate to the pickup location.

        self.transition(State.NAVIGATE_TO_PICKUP)

        self.check_turn_clearance()

        for waypoint in pickup_waypoints[1:]:

            self.navigate(waypoint)

        self.pickup_error = self.verify_goal(
            self.pickup
        )

        # Wait and physically attach the payload.

        self.transition(State.LOAD)

        self.loading_time = self.stationary_wait(
            2.0, self.pickup
        )

        self.loaded = True

        self.verify_goal(self.pickup)

        print('Physical loading complete')

        remaining = delivery_waypoints[1:]

        # Back out if the delivery route exits
        # through the same entrance.

        if self.backup_required:

            self.transition(State.BACKUP)

            self.reverse_to(self.start)

            self.backup_error = self.verify_goal(
                self.start
            )

            remaining = remaining[1:]

        # Execute the remaining delivery route.

        self.transition(State.NAVIGATE_TO_STATION)

        for index, waypoint in enumerate(remaining):

            print(
                f'Delivery waypoint: {waypoint}'
            )

            self.check_sensors()

            if (
                not self.backup_required
                and index == 0
            ):

                # Station B continues straight
                # through the north entrance.

                if abs(wrap(
                    self.pose[2] - math.pi / 2
                )) > 0.12:

                    raise RuntimeError(
                        'Unsafe aisle heading'
                    )

                self.navigate(
                    waypoint, aligned=True
                )

            else:

                # Rotate only in wider areas.

                self.check_turn_clearance()
                self.navigate(waypoint)

            self.verify_goal(waypoint)

        self.delivery_error = self.verify_goal(
            self.station
        )

        # Wait, detach and remove the payload.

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

    def print_results(self):

        x, y, yaw = self.pose

        duration = (
            self.sim_time - self.mission_start
        )

        print('\n' + '=' * 55)
        print('MULTI-STATION DELIVERY RESULTS')
        print('=' * 55)

        print(
            f'Requested workstation: '
            f'{self.station_name}'
        )

        print(
            f'Planned distance: '
            f'{self.planned_distance:.2f} m'
        )

        print(
            f'Pickup error: '
            f'{self.pickup_error:.3f} m'
        )

        print(
            f'Backup required: '
            f'{self.backup_required}'
        )

        if self.backup_error is not None:

            print(
                f'Backup error: '
                f'{self.backup_error:.3f} m'
            )

        print(
            f'Delivery error: '
            f'{self.delivery_error:.3f} m'
        )

        print(
            f'Loading wait: '
            f'{self.loading_time:.2f} s'
        )

        print(
            f'Unloading wait: '
            f'{self.unloading_time:.2f} s'
        )

        print(
            f'Final position: '
            f'({x:.3f}, {y:.3f})'
        )

        print(
            f'Final heading: '
            f'{math.degrees(yaw):.2f} deg'
        )

        print(
            f'Total simulation time: '
            f'{duration:.2f} s'
        )

        print(
            f'Final payload state: '
            f'{self.payload_state}'
        )

        print(
            f'Final FSM state: '
            f'{self.state.name}'
        )

        print('RESULT: PASS')


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        '--station',
        required=True,
        choices=['A', 'B', 'C']
    )

    args = parser.parse_args()

    rclpy.init()

    node = MultiStationDelivery(args.station)

    try:

        print(
            'Waiting for sensors and payload bridge...'
        )

        deadline = time.monotonic() + 15.0

        while rclpy.ok() and (
            node.pose is None
            or not node.points
            or node.sim_time is None
            or node.pub.get_subscription_count() == 0
            or node.attach_pub.get_subscription_count() == 0
            or node.detach_pub.get_subscription_count() == 0
            or node.count_publishers('/payload/state') == 0
        ):

            if time.monotonic() > deadline:

                raise RuntimeError(
                    'ROS connection timeout'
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

    except (RuntimeError, KeyboardInterrupt) as exc:

        node.transition(State.FAILED)

        print(f'RESULT: FAIL - {exc}')

    finally:

        if rclpy.ok():
            node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
