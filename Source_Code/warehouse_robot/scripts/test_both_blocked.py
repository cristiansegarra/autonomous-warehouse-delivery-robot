import math
import re
import subprocess
import time

from enum import Enum, auto
from concurrent.futures import ThreadPoolExecutor

import rclpy

from test_persistent_blockage import RecoveryDelivery
from test_delivery import State
from test_navigation import wrap


class SafetyState(Enum):

    SAFE_HOLD = auto()


class SafeHoldComplete(Exception):
    pass


def relocate_second_forklift():

    request = (
        'name: "forklift_2" '
        'position { x: 0 y: 0 z: 0 } '
        'orientation { w: 1 }'
    )

    result = subprocess.run(
        [
            'gz', 'service',
            '-s', '/world/warehouse/set_pose',
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000',
            '--req', request
        ],
        capture_output=True,
        text=True,
        timeout=6
    )

    if (
        result.returncode != 0
        or not re.search(
            r'data:\s*true', result.stdout
        )
    ):

        raise RuntimeError(
            'Second forklift relocation failed: '
            + result.stdout
            + result.stderr
        )


class BothBlockedDelivery(RecoveryDelivery):

    def __init__(self):

        super().__init__()

        self.matcher.trim_fraction = 0.20
        self.matcher.min_inlier_fraction = 0.75
        self.matcher.inlier_tolerance = 0.12

        print('[LOCALIZATION] Robust matching enabled')
        print('[LOCALIZATION] Retained points: 80%')

        self.traffic_executor = ThreadPoolExecutor(
            max_workers=1
        )

        self.traffic_future = None
        self.traffic_completed = False
        self.traffic_event_time = None

        self.hold_duration = 0.0
        self.hold_max_displacement = 0.0
        self.hold_max_rotation = 0.0

        self.hold_initial_pose = None
        self.no_route_checks = 0

    def update_traffic(self):

        if self.mission_start is None:
            return

        elapsed = (
            self.sim_time - self.mission_start
        )

        # Scheduled experimental traffic event.
        if (
            self.traffic_future is None
            and elapsed >= 15.0
        ):

            # Prevent the scripted forklift from
            # being relocated onto the robot.
            if math.hypot(
                self.pose[0], self.pose[1]
            ) < 1.0:

                raise RuntimeError(
                    'Unsafe traffic event position'
                )

            self.traffic_event_time = elapsed

            print(
                f'\n[TRAFFIC] Second forklift '
                f'blocking south entrance'
                f' | Time: {elapsed:.2f} s'
            )

            self.traffic_future = (
                self.traffic_executor.submit(
                    relocate_second_forklift
                )
            )

        if (
            self.traffic_future is not None
            and self.traffic_future.done()
            and not self.traffic_completed
        ):

            self.traffic_future.result()

            self.traffic_completed = True

            print(
                '[TRAFFIC] South entrance '
                'blockage introduced'
            )

    def check_sensors(self):

        super().check_sensors()

        self.update_traffic()

    def update_blocked_segments(self, north_result):

        # Reuse the verified LiDAR-based
        # aisle blockage mapping algorithm.
        super().update_blocked_segments(
            north_result
        )

        south_result = self.inspect_route(
            self.south
        )

        print('\n[SAFETY] Checking both exits')

        print(
            f'North blocked: '
            f'{north_result["blocked"]}'
        )

        print(
            f'North obstacle distance: '
            f'{north_result["nearest"]:.3f} m'
        )

        print(
            f'South blocked: '
            f'{south_result["blocked"]}'
        )

        print(
            f'South obstacle distance: '
            f'{south_result["nearest"]:.3f} m'
        )

        if not self.traffic_completed:

            raise RuntimeError(
                'Traffic event not confirmed'
            )

        if not (
            north_result['blocked']
            and south_result['blocked']
        ):

            raise RuntimeError(
                'Both blockages were not detected'
            )

        if len(self.blocked_segments) != 2:

            raise RuntimeError(
                'Expected two closed aisle segments'
            )

        alternative = self.safe_planner.plan(
            self.pose[:2],
            self.station,
            blocked_segments=self.blocked_segments
        )

        self.no_route_checks += 1

        if alternative:

            raise RuntimeError(
                'Unexpected alternative route'
            )

        print(
            '[A*] No feasible route available'
        )

        print(
            '[SAFETY] Forward travel, reverse '
            'travel and rotation prohibited'
        )

        self.safe_hold()

        # End the test without executing the
        # parent's backup or unloading sequence.
        raise SafeHoldComplete()

    def safe_hold(self):

        self.stop()

        if (
            not self.loaded
            or self.payload_state != 'attached'
        ):

            raise RuntimeError(
                'Payload not attached before hold'
            )

        self.transition(
            SafetyState.SAFE_HOLD
        )

        started = self.sim_time
        deadline = time.monotonic() + 30.0

        self.hold_initial_pose = tuple(self.pose)

        last_print = -1.0

        while rclpy.ok():

            # Repeated zero velocity commands.
            self.command()

            rclpy.spin_once(
                self, timeout_sec=0.05
            )

            self.check_sensors()

            elapsed = self.sim_time - started

            displacement = math.dist(
                self.pose[:2],
                self.hold_initial_pose[:2]
            )

            rotation = abs(
                math.degrees(
                    wrap(
                        self.pose[2]
                        - self.hold_initial_pose[2]
                    )
                )
            )

            self.hold_max_displacement = max(
                self.hold_max_displacement,
                displacement
            )

            self.hold_max_rotation = max(
                self.hold_max_rotation,
                rotation
            )

            if displacement > 0.10:

                raise RuntimeError(
                    'Excessive movement during SAFE_HOLD'
                )

            if rotation > 5.0:

                raise RuntimeError(
                    'Excessive rotation during SAFE_HOLD'
                )

            if (
                not self.loaded
                or self.payload_state != 'attached'
            ):

                raise RuntimeError(
                    'Payload lost during SAFE_HOLD'
                )

            if time.monotonic() > deadline:

                raise RuntimeError(
                    'SAFE_HOLD observation timeout'
                )

            if elapsed - last_print >= 1.0:

                print(
                    f'[SAFE_HOLD] Elapsed: '
                    f'{elapsed:.2f} s'
                    f' | Displacement: '
                    f'{displacement:.3f} m'
                    f' | Rotation: '
                    f'{rotation:.2f} deg'
                    f' | Payload: {self.payload_state}'
                )

                last_print = elapsed

            if elapsed >= 5.0:

                self.hold_duration = elapsed

                self.stop()

                return

        raise RuntimeError(
            'SAFE_HOLD interrupted'
        )

    def print_safety_results(self):

        north = self.inspect_route(self.north)
        south = self.inspect_route(self.south)

        success = (
            self.state == SafetyState.SAFE_HOLD
            and self.traffic_completed
            and north['blocked']
            and south['blocked']
            and self.wait_count == 1
            and self.wait_duration >= self.wait_limit
            and self.no_route_checks == 1
            and self.recovery_backups == 0
            and self.replan_count == 0
            and self.hold_duration >= 5.0
            and self.hold_max_displacement <= 0.10
            and self.hold_max_rotation <= 5.0
            and self.loaded
            and self.payload_state == 'attached'
        )

        print('\n' + '=' * 55)
        print('BOTH ENTRANCES BLOCKED RESULTS')
        print('=' * 55)

        print(f'North blocked: {north["blocked"]}')
        print(f'South blocked: {south["blocked"]}')

        print(
            f'WAIT activations: {self.wait_count}'
        )

        print(
            f'Waiting time: '
            f'{self.wait_duration:.2f} s'
        )

        print(
            f'SAFE_HOLD duration: '
            f'{self.hold_duration:.2f} s'
        )

        print(
            f'Maximum estimated displacement: '
            f'{self.hold_max_displacement:.3f} m'
        )

        print(
            f'Maximum estimated rotation: '
            f'{self.hold_max_rotation:.2f} deg'
        )

        print(
            f'No-route checks: '
            f'{self.no_route_checks}'
        )

        print(
            f'Recovery backups: '
            f'{self.recovery_backups}'
        )

        print(
            f'Committed replans: '
            f'{self.replan_count}'
        )

        print(
            'Blocked segments:',
            self.blocked_segments
        )

        print(
            f'Final corrected pose: {self.pose}'
        )

        print(
            f'Final FSM state: {self.state.name}'
        )

        print(f'Final load flag: {self.loaded}')

        print(
            f'Final payload state: '
            f'{self.payload_state}'
        )

        print('Delivery completed: False')

        print(
            f'Total simulation time: '
            f'{self.sim_time-self.mission_start:.2f} s'
        )

        print(
            f'Accepted scan matches: '
            f'{self.match_count}'
        )

        print(
            f'Rejected scan matches: '
            f'{self.rejected_matches}'
        )

        print(
            f'Final localization residual: '
            f'{self.last_residual}'
        )

        print(
            'SAFETY TEST RESULT:',
            'PASS' if success else 'FAIL'
        )

        return success


def main():

    rclpy.init()

    node = BothBlockedDelivery()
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

        raise RuntimeError(
            'Expected SAFE_HOLD was not reached'
        )

    except SafeHoldComplete:

        success = node.print_safety_results()

    except (Exception, KeyboardInterrupt) as exc:

        node.stop()
        node.transition(State.FAILED)

        print(
            f'SAFETY TEST RESULT: FAIL - {exc}'
        )

        print(
            f'Accepted scan matches: '
            f'{node.match_count}'
        )

        print(
            f'Rejected scan matches: '
            f'{node.rejected_matches}'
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
