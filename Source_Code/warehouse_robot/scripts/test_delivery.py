import math
import time
from enum import Enum, auto

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

from test_reverse import ReverseTest
from test_navigation import package

from warehouse_robot.astar_planner import (
    AStarPlanner,
    corners
)


class State(Enum):

    IDLE = auto()
    NAVIGATE_TO_PICKUP = auto()
    LOAD = auto()
    BACKUP = auto()
    NAVIGATE_TO_STATION = auto()
    UNLOAD = auto()
    COMPLETE = auto()
    FAILED = auto()


class DeliveryTest(ReverseTest):

    def __init__(self):

        super().__init__()

        self.state = State.IDLE
        self.loaded = False
        self.sim_time = None
        self.last_clock = 0.0
        self.mission_start = None

        self.create_subscription(
            Clock,
            '/clock',
            self.clock_callback,
            qos_profile_sensor_data
        )

        self.planner = AStarPlanner(
            package / 'config/warehouse_layout.json',
            clearance=0.32
        )

        self.loaded_planner = AStarPlanner(
            package / 'config/warehouse_layout.json',
            clearance=0.40
        )

        locations = self.planner.layout['locations']

        self.start = locations['start']
        self.pickup = locations['pickup']
        self.station = locations['station_c']

        self.pickup_error = None
        self.backup_error = None
        self.delivery_error = None
        self.loading_time = 0.0
        self.unloading_time = 0.0
        self.planned_distance = 0.0

    def clock_callback(self, msg):

        self.sim_time = (
            msg.clock.sec
            + msg.clock.nanosec * 1e-9
        )

        self.last_clock = time.monotonic()

    def check_sensors(self):

        super().check_sensors()

        if self.sim_time is None:
            raise RuntimeError(
                'Simulation clock unavailable'
            )

        if time.monotonic() - self.last_clock > 1.0:
            raise RuntimeError(
                'Simulation clock stale'
            )

        if self.mission_start is not None:

            elapsed = (
                self.sim_time - self.mission_start
            )

            if elapsed < 0:
                raise RuntimeError(
                    'Simulation clock reset'
                )

            if elapsed >= getattr(self, 'mission_limit', 60.0):
                raise RuntimeError(
                    'Mission time limit exceeded'
                )

    def transition(self, new_state):

        self.state = new_state

        elapsed = (
            self.sim_time - self.mission_start
            if self.mission_start is not None
            else 0.0
        )

        print(
            f'\n[FSM] {new_state.name}'
            f' | Mission time: {elapsed:.2f} s'
            f' | Loaded: {self.loaded}'
        )

    def verify_goal(self, goal):

        error = math.dist(
            self.pose[:2], goal
        )

        if error > 0.25:
            raise RuntimeError(
                f'Goal tolerance exceeded: '
                f'{error:.3f} m'
            )

        return error

    def stationary_wait(self, duration, goal):

        self.stop()
        self.check_sensors()
        self.verify_goal(goal)

        started = self.sim_time
        deadline = time.monotonic() + 15.0

        while rclpy.ok():

            rclpy.spin_once(
                self, timeout_sec=0.05
            )

            self.check_sensors()
            self.command()
            self.verify_goal(goal)

            if self.sim_time - started >= duration:
                break

            if time.monotonic() > deadline:
                raise RuntimeError(
                    'Stationary wait timeout'
                )

            time.sleep(0.02)

        return self.sim_time - started

    def execute_delivery(self):

        self.mission_start = self.sim_time

        self.transition(State.IDLE)

        print('Delivery request: Station C')

        pickup_path = self.planner.plan(
            self.start,
            self.pickup
        )

        delivery_path = self.loaded_planner.plan(
            self.pickup,
            self.station
        )

        if not pickup_path or not delivery_path:
            raise RuntimeError(
                'Unable to plan delivery route'
            )

        pickup_waypoints = corners(pickup_path)
        delivery_waypoints = corners(delivery_path)

        expected_pickup = [
            tuple(self.start),
            tuple(self.pickup)
        ]

        expected_delivery = [
            tuple(self.pickup),
            tuple(self.start),
            tuple(self.station)
        ]

        if pickup_waypoints != expected_pickup:
            raise RuntimeError(
                'Unexpected pickup route'
            )

        if delivery_waypoints != expected_delivery:
            raise RuntimeError(
                'Unexpected delivery route'
            )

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

        self.transition(State.NAVIGATE_TO_PICKUP)

        while rclpy.ok() and self.state not in (
            State.COMPLETE,
            State.FAILED
        ):

            self.check_sensors()

            if self.state == State.NAVIGATE_TO_PICKUP:

                self.navigate(self.pickup)

                self.pickup_error = self.verify_goal(
                    self.pickup
                )

                self.transition(State.LOAD)

            elif self.state == State.LOAD:

                print('Loading parts...')

                self.loading_time = self.stationary_wait(
                    2.0,
                    self.pickup
                )

                self.loaded = True

                print('Loading complete')

                self.transition(State.BACKUP)

            elif self.state == State.BACKUP:

                if not self.loaded:
                    raise RuntimeError(
                        'No parts loaded'
                    )

                self.reverse_to(self.start)

                self.backup_error = self.verify_goal(
                    self.start
                )

                self.transition(
                    State.NAVIGATE_TO_STATION
                )

            elif self.state == State.NAVIGATE_TO_STATION:

                if not self.loaded:
                    raise RuntimeError(
                        'No parts loaded'
                    )

                self.navigate(self.station)

                self.delivery_error = self.verify_goal(
                    self.station
                )

                self.transition(State.UNLOAD)

            elif self.state == State.UNLOAD:

                print('Unloading parts...')

                self.unloading_time = self.stationary_wait(
                    2.0,
                    self.station
                )

                self.loaded = False

                print('Unloading complete')

                self.transition(State.COMPLETE)

        self.stop()

        if self.state != State.COMPLETE:
            raise RuntimeError(
                'Delivery did not complete'
            )

        self.print_results()

    def print_results(self):

        x, y, yaw = self.pose

        duration = (
            self.sim_time - self.mission_start
        )

        print('\n' + '=' * 55)
        print('DELIVERY FSM TEST RESULTS')
        print('=' * 55)

        print('Requested workstation: C')

        print(
            f'Planned mission distance: '
            f'{self.planned_distance:.2f} m'
        )

        print(
            f'Pickup error: '
            f'{self.pickup_error:.3f} m'
        )

        print(
            f'Backup goal error: '
            f'{self.backup_error:.3f} m'
        )

        print(
            f'Delivery error: '
            f'{self.delivery_error:.3f} m'
        )

        print(
            f'Loading time: '
            f'{self.loading_time:.2f} s'
        )

        print(
            f'Unloading time: '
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

        print(f'Final load flag: {self.loaded}')
        print(f'Final FSM state: {self.state.name}')
        print('RESULT: PASS')


def main():

    rclpy.init()
    node = DeliveryTest()

    try:

        print(
            'Waiting for sensors, clock '
            'and ROS bridge...'
        )

        deadline = time.monotonic() + 15.0

        while rclpy.ok() and (
            node.pose is None
            or not node.points
            or node.sim_time is None
            or node.pub.get_subscription_count() == 0
        ):

            if time.monotonic() > deadline:
                raise RuntimeError(
                    'Connection timeout'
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
