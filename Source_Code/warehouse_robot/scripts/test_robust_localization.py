import math
import time

import rclpy

from test_navigation import NavigationTest, package
from warehouse_robot.localization import ScanMatcher


def main():

    rclpy.init()
    node = NavigationTest()

    try:

        deadline = time.monotonic() + 10.0

        while node.pose is None or not node.points:

            rclpy.spin_once(node, timeout_sec=0.1)

            if time.monotonic() > deadline:

                raise RuntimeError('Sensor timeout')

        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:

            rclpy.spin_once(node, timeout_sec=0.1)

        node.check_sensors()

        points = list(node.points)
        prior = tuple(node.pose)

        matcher = ScanMatcher(
            package / 'config/warehouse_layout.json'
        )

        print('\nROBUST LOCALIZATION COMPARISON')
        print('=' * 55)

        for name, trim in [
            ('Original matching', 0.0),
            ('Robust matching', 0.20)
        ]:

            matcher.trim_fraction = trim

            started = time.monotonic()

            pose, residual = matcher.match(
                points,
                prior
            )

            runtime = time.monotonic() - started

            print(f'\n{name}')

            print(
                f'Position: '
                f'({pose[0]:.3f}, {pose[1]:.3f})'
            )

            print(
                f'Heading: '
                f'{math.degrees(pose[2]):.2f} deg'
            )

            print(f'Residual: {residual:.4f} m')
            print(f'Runtime: {runtime:.3f} s')

            print(
                'Acceptance:',
                'PASS' if residual <= 0.08 else 'REJECTED'
            )

        print('\nDiagnostic complete.')

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
