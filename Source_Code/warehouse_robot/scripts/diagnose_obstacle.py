import math
import time
import rclpy

from test_navigation import NavigationTest


def main():

    rclpy.init()
    node = NavigationTest()

    try:

        deadline = time.monotonic() + 5.0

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

        # Collect fresh sensor readings.
        deadline = time.monotonic() + 2.0

        while time.monotonic() < deadline:

            rclpy.spin_once(
                node, timeout_sec=0.1
            )

        node.check_sensors()

        x, y, yaw = node.pose

        print('\nROBOT POSITION')
        print(f'X: {x:.3f} m')
        print(f'Y: {y:.3f} m')
        print(f'Heading: {math.degrees(yaw):.2f} deg')

        print(
            f'\nValid LiDAR points: '
            f'{len(node.points)}'
        )

        # Same forward detection zone used
        # by our loaded multi-station controller.
        blocked = [
            (px, py)
            for px, py in node.points
            if 0.0 < px <= 0.50
            and abs(py) <= 0.30
        ]

        print(
            f'Points triggering obstacle guard: '
            f'{len(blocked)}'
        )

        print('\nBLOCKING POINTS')

        for px, py in sorted(
            blocked,
            key=lambda p: math.hypot(*p)
        )[:15]:

            wx = (
                x + px * math.cos(yaw)
                - py * math.sin(yaw)
            )

            wy = (
                y + px * math.sin(yaw)
                + py * math.cos(yaw)
            )

            print(
                f'Local: ({px:.3f}, {py:.3f})'
                f' | World: ({wx:.3f}, {wy:.3f})'
                f' | Range: {math.hypot(px, py):.3f} m'
            )

        print('\nCLOSEST LIDAR POINTS')

        for px, py in sorted(
            node.points,
            key=lambda p: math.hypot(*p)
        )[:10]:

            print(
                f'X: {px:.3f}'
                f' | Y: {py:.3f}'
                f' | Range: {math.hypot(px, py):.3f} m'
            )

        print('\nDiagnostic complete.')


    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
