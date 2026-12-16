import math
import time
import csv

import rclpy

from test_wait_behavior import WaitDelivery
from test_delivery import State
from test_navigation import package

from warehouse_robot.scripted_traffic import (
    ScriptedTraffic
)


class MovingTrafficDelivery(WaitDelivery):

    def __init__(self):

        super().__init__()

        self.matcher.trim_fraction = 0.20
        self.matcher.min_inlier_fraction = 0.75
        self.matcher.inlier_tolerance = 0.12

        self.traffic = ScriptedTraffic()

        self.forklift_y = 1.75
        self.target_y = 5.25

        self.step_distance = 0.05
        self.step_interval = 0.10

        self.next_update = 2.0
        self.pending_y = None
        self.pending_time = None

        self.motion_records = []

    def update_traffic(self):

        if self.mission_start is None:
            return

        elapsed = self.mission_elapsed()

        # Confirm the previous motion command.

        if self.clear_future is not None:

            if not self.clear_future.done():
                return

            self.clear_future.result()

            self.clear_future = None
            self.forklift_y = self.pending_y

            self.motion_records.append({
                'step': len(self.motion_records) + 1,
                'command_time_s': self.pending_time,
                'acknowledged_time_s': elapsed,
                'x_m': 0.0,
                'y_m': self.forklift_y
            })

            if len(self.motion_records) % 10 == 0:

                print(
                    f'[TRAFFIC] Forklift y: '
                    f'{self.forklift_y:.2f} m'
                    f' | Time: {elapsed:.2f} s'
                )

            if self.forklift_y >= self.target_y - 1e-8:

                self.relocation_done = True

                print(
                    '[TRAFFIC] Forklift motion complete'
                )

                return

        if self.relocation_done:
            return

        if elapsed < self.next_update:
            return

        if self.clear_command_time is None:

            self.clear_command_time = elapsed

            print(
                f'[TRAFFIC] Scheduled motion started'
                f' | Time: {elapsed:.2f} s'
            )

        self.pending_y = min(
            self.target_y,
            round(
                self.forklift_y + self.step_distance,
                6
            )
        )

        self.pending_time = elapsed

        self.next_update = (
            elapsed + self.step_interval
        )

        # Run transport requests outside the
        # navigation thread.

        self.clear_future = self.traffic_executor.submit(
            self.traffic.set_pose,
            'forklift_1',
            0.0,
            self.pending_y,
            math.pi / 2
        )

    def print_motion_results(self):

        wait_pass = self.print_wait_results()

        output = (
            package / 'results/moving_traffic_trajectory.csv'
        )

        with output.open('w', newline='') as file:

            writer = csv.DictWriter(
                file,
                fieldnames=[
                    'step',
                    'command_time_s',
                    'acknowledged_time_s',
                    'x_m',
                    'y_m'
                ]
            )

            writer.writeheader()
            writer.writerows(self.motion_records)

        motion_pass = (
            wait_pass
            and self.relocation_done
            and len(self.motion_records) == 70
            and abs(self.forklift_y - 5.25) < 1e-6
            and not self.loaded
        )

        print('\n' + '=' * 55)
        print('MOVING TRAFFIC RESULTS')
        print('=' * 55)

        print(
            'Acknowledged motion updates:',
            len(self.motion_records)
        )

        print(
            f'Final commanded forklift Y: '
            f'{self.forklift_y:.2f} m'
        )

        print(
            'LiDAR clearance confirmation:',
            self.clear_confirmation_time
        )

        print(
            f'Forklift motion completed: '
            f'{self.relocation_done}'
        )

        print(
            'MOVING TRAFFIC TEST RESULT:',
            'PASS' if motion_pass else 'FAIL'
        )

        print(f'Trajectory saved: {output}')

        return motion_pass


def main():

    traffic = ScriptedTraffic()

    traffic.set_pose(
        'forklift_1',
        0.0,
        1.75,
        math.pi / 2
    )

    rclpy.init()

    node = MovingTrafficDelivery()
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

        success = node.print_motion_results()

    except (Exception, KeyboardInterrupt) as exc:

        node.stop()
        node.transition(State.FAILED)

        print(
            f'MOVING TRAFFIC TEST RESULT: FAIL - {exc}'
        )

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
