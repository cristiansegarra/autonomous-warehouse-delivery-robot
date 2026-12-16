import math
import time

import rclpy

from test_navigation import (
    NavigationTest,
    package,
    wrap
)

from warehouse_robot.localization import (
    ScanMatcher
)


def main():

    rclpy.init()
    node = NavigationTest()

    try:

        print('Waiting for LiDAR and odometry...')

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

        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:

            rclpy.spin_once(
                node, timeout_sec=0.1
            )

        node.check_sensors()

        matcher = ScanMatcher(
            package
            / 'config/warehouse_layout.json'
        )

        prior = node.pose
        points = list(node.points)

        started = time.monotonic()

        corrected, residual = matcher.match(
            points, prior
        )

        runtime = time.monotonic() - started

        x0, y0, yaw0 = prior
        x1, y1, yaw1 = corrected

        print('\n' + '=' * 50)
        print('LOCALIZATION TEST RESULTS')
        print('=' * 50)

        print('\nOriginal odometry:')

        print(f'X: {x0:.3f} m')
        print(f'Y: {y0:.3f} m')
        print(
            f'Heading: '
            f'{math.degrees(yaw0):.2f} deg'
        )

        print('\nLiDAR-corrected pose:')

        print(f'X: {x1:.3f} m')
        print(f'Y: {y1:.3f} m')
        print(
            f'Heading: '
            f'{math.degrees(yaw1):.2f} deg'
        )

        print('\nPose correction:')

        print(
            f'Position: '
            f'{math.hypot(x1-x0, y1-y0):.3f} m'
        )

        print(
            f'Heading: '
            f'{math.degrees(wrap(yaw1-yaw0)):.2f} deg'
        )

        print(
            f'Capped RMS map residual: '
            f'{residual:.4f} m'
        )

        print(
            f'Computation time: '
            f'{runtime:.3f} s'
        )

        print('\nLocalization diagnostic complete.')

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
