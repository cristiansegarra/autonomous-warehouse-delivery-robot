import math
import re
import subprocess
import time

import rclpy

from test_navigation import (
    NavigationTest,
    package
)

from warehouse_robot.blockage_detector import (
    BlockageDetector
)

from warehouse_robot.localization import ScanMatcher


def move_forklift(x, y):

    request = (
        'name: "forklift_1" '
        f'position {{ x: {x} y: {y} z: 0 }} '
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
            'Forklift relocation failed: '
            + result.stdout
            + result.stderr
        )


def collect_scans(node, duration=1.5):

    deadline = time.monotonic() + duration

    while time.monotonic() < deadline:

        rclpy.spin_once(
            node, timeout_sec=0.05
        )

    node.check_sensors()


def main():

    rclpy.init()
    node = NavigationTest()

    try:

        deadline = time.monotonic() + 10.0

        while (
            node.pose is None
            or not node.points
        ):

            rclpy.spin_once(
                node, timeout_sec=0.1
            )

            if time.monotonic() > deadline:
                raise RuntimeError(
                    'Sensor connection timeout'
                )

        collect_scans(node)

        if math.hypot(
            node.pose[0], node.pose[1]
        ) > 0.10:

            raise RuntimeError(
                'Robot must be at the starting marker'
            )

        detector = BlockageDetector()

        matcher = ScanMatcher(
            package / 'config/warehouse_layout.json'
        )

        goal = (0.0, 2.75)

        tests = [
            (
                'Clear central aisle',
                2.75, 2.75, False
            ),
            (
                'Forklift beyond pickup',
                0.0, 3.75, False
            ),
            (
                'Forklift before pickup',
                0.0, 1.75, True
            )
        ]

        passed = 0

        for name, fx, fy, expected in tests:

            print('\n' + '=' * 55)
            print(name)
            print('=' * 55)

            move_forklift(fx, fy)

            collect_scans(node)

            # Use the known initial pose estimate
            # for this stationary detection test.
            result = detector.inspect(
                node.points,
                node.pose,
                goal
            )

            # Also assess scan-matching performance
            # in the presence of the forklift.
            corrected, residual = matcher.match(
                node.points,
                node.pose
            )

            print(
                f'Forklift test position: '
                f'({fx:.2f}, {fy:.2f})'
            )

            print(
                f'Distance to goal: '
                f'{result["remaining"]:.3f} m'
            )

            print(
                f'Goal-aware detection limit: '
                f'{result["limit"]:.3f} m'
            )

            print(
                f'Nearest aisle obstacle: '
                f'{result["nearest"]:.3f} m'
            )

            print(
                f'Aisle points: '
                f'{result["aisle_points"]}'
            )

            print(
                f'Blocking points: '
                f'{result["blocking_points"]}'
            )

            print(
                f'Scan matching residual: '
                f'{residual:.4f} m'
            )

            print(
                f'Corrected robot pose: '
                f'({corrected[0]:.3f}, '
                f'{corrected[1]:.3f})'
            )

            print(f'Expected blocked: {expected}')
            print(f'Detected blocked: {result["blocked"]}')

            success = (
                result['blocked'] == expected
            )

            if name == 'Forklift beyond pickup':

                success = (
                    success
                    and math.isfinite(result['nearest'])
                    and result['aisle_points'] >= 3
                )

            passed += int(success)

            print(
                'RESULT:',
                'PASS' if success else 'FAIL'
            )

        print('\n' + '=' * 55)
        print(f'Blockage tests passed: {passed}/3')
        print('=' * 55)

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
