import math
import time

from enum import Enum, auto
from concurrent.futures import ThreadPoolExecutor

import rclpy

from test_localized_delivery import LocalizedDelivery
from test_delivery import State
from test_blockage import move_forklift

from warehouse_robot.blockage_detector import (
    BlockageDetector
)


class TrafficState(Enum):

    WAIT = auto()


class WaitDelivery(LocalizedDelivery):

    def __init__(self):

        super().__init__('C')

        self.detector = BlockageDetector()

        self.traffic_executor = ThreadPoolExecutor(
            max_workers=1
        )

        self.clear_future = None
        self.clear_command_time = None
        self.relocation_done = False

        self.wait_count = 0
        self.wait_duration = 0.0
        self.wait_max_displacement = 0.0
        self.clear_confirmation_time = None

    def mission_elapsed(self):

        return self.sim_time - self.mission_start

    def update_traffic(self):

        if self.mission_start is None:
            return

        # Predetermined experimental traffic event.
        # This does not depend on the robot's FSM state.

        if (
            self.clear_future is None
            and self.mission_elapsed() >= 6.0
        ):

            self.clear_command_time = (
                self.mission_elapsed()
            )

            print(
                f'\n[TRAFFIC] Scheduled forklift clearance'
                f' | Time: '
                f'{self.clear_command_time:.2f} s'
            )

            self.clear_future = self.traffic_executor.submit(
                move_forklift, 2.75, 2.75
            )

        if (
            self.clear_future is not None
            and self.clear_future.done()
            and not self.relocation_done
        ):

            self.clear_future.result()

            self.relocation_done = True

            print(
                '[TRAFFIC] Forklift relocation accepted'
            )

    def check_sensors(self):

        super().check_sensors()

        self.update_traffic()

    def inspect_route(self, goal):

        return self.detector.inspect(
            self.points,
            self.pose,
            goal
        )

    def wait_for_route(self, goal):

        self.stop()
        self.check_sensors()

        result = self.inspect_route(goal)

        if not result['blocked']:

            raise RuntimeError(
                'Expected initial blockage not detected'
            )

        print(
            f'\n[BLOCKAGE] Route obstructed'
            f' | Obstacle: {result["nearest"]:.3f} m'
            f' | Goal: {result["remaining"]:.3f} m'
        )

        self.wait_count += 1

        self.transition(TrafficState.WAIT)

        started = self.sim_time
        initial_position = self.pose[:2]

        deadline = time.monotonic() + 30.0

        clear_scans = 0
        previous_scan = -1.0
        last_print = -1.0

        while rclpy.ok():

            self.command()

            rclpy.spin_once(
                self, timeout_sec=0.05
            )

            self.check_sensors()

            elapsed = self.sim_time - started

            displacement = math.dist(
                initial_position,
                self.pose[:2]
            )

            self.wait_max_displacement = max(
                self.wait_max_displacement,
                displacement
            )

            if displacement > 0.10:

                raise RuntimeError(
                    'Robot displaced during WAIT'
                )

            if elapsed >= 12.0:

                raise RuntimeError(
                    'Maximum waiting time exceeded'
                )

            if time.monotonic() > deadline:

                raise RuntimeError(
                    'WAIT wall-clock timeout'
                )

            # Count only newly received scans.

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

                self.clear_confirmation_time = (
                    self.mission_elapsed()
                )

                print(
                    '\n[BLOCKAGE] Route clear'
                    ' | Confirmed by 3 LiDAR scans'
                )

                print(
                    f'[WAIT] Completed after '
                    f'{self.wait_duration:.2f} s'
                )

                self.transition(
                    State.NAVIGATE_TO_PICKUP
                )

                return

        raise RuntimeError('WAIT interrupted')

    def navigate(self, goal, aligned=False):

        # Check the pickup route before entering.
        if (
            self.state == State.NAVIGATE_TO_PICKUP
            and self.wait_count == 0
        ):

            self.wait_for_route(goal)

        return super().navigate(
            goal, aligned=aligned
        )

    def print_wait_results(self):

        print('\n' + '=' * 55)
        print('TEMPORARY BLOCKAGE TEST RESULTS')
        print('=' * 55)

        print(
            f'WAIT activations: {self.wait_count}'
        )

        print(
            f'Total waiting time: '
            f'{self.wait_duration:.2f} s'
        )

        print(
            f'Maximum estimated displacement '
            f'during WAIT: '
            f'{self.wait_max_displacement:.3f} m'
        )

        print(
            f'Forklift clearance command time: '
            f'{self.clear_command_time}'
        )

        print(
            f'LiDAR clearance confirmation time: '
            f'{self.clear_confirmation_time}'
        )

        print('Replans: 0')

        print(
            f'Total simulation time: '
            f'{self.mission_elapsed():.2f} s'
        )

        print(
            f'Final FSM state: {self.state.name}'
        )

        print(
            f'Final payload state: '
            f'{self.payload_state}'
        )

        success = (
            self.wait_count == 1
            and 0.0 < self.wait_duration < 12.0
            and self.wait_max_displacement <= 0.10
            and self.relocation_done
            and self.clear_confirmation_time is not None
            and self.clear_command_time is not None
            and self.clear_confirmation_time
                >= self.clear_command_time
            and self.state == State.COMPLETE
            and self.payload_state == 'detached'
        )

        print(
            'WAIT TEST RESULT:',
            'PASS' if success else 'FAIL'
        )

        return success


def main():

    # Establish the blocked-aisle test condition.

    print('Preparing temporary blockage scenario...')

    move_forklift(0.0, 1.75)

    rclpy.init()

    node = WaitDelivery()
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

        success = node.print_wait_results()

    except (RuntimeError, KeyboardInterrupt) as exc:

        node.transition(State.FAILED)

        print(f'WAIT TEST RESULT: FAIL - {exc}')

    finally:

        if rclpy.ok():
            node.stop()

        node.traffic_executor.shutdown(wait=True)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
