import math
import time

import rclpy

from test_navigation import (
    NavigationTest,
    wrap,
    clamp,
    package
)

from warehouse_robot.astar_planner import AStarPlanner


class ReverseTest(NavigationTest):

    def rear_blocked(self):
        return any(
            -0.45 <= x < -0.05
            and abs(y) <= 0.30
            for x, y in self.points
        )

    def reverse_to(self, goal):

        deadline = time.monotonic() + 35.0
        last_print = 0.0
        initial_yaw = self.pose[2]

        max_lateral_error = 0.0
        max_heading_error = 0.0

        try:
            while rclpy.ok():

                rclpy.spin_once(
                    self, timeout_sec=0.05
                )

                now = time.monotonic()

                if now > deadline:
                    raise RuntimeError(
                        'Reverse navigation timeout'
                    )

                self.check_sensors()

                x, y, yaw = self.pose

                distance = math.hypot(
                    goal[0] - x,
                    goal[1] - y
                )

                heading_change = abs(
                    wrap(yaw - initial_yaw)
                )

                max_lateral_error = max(
                    max_lateral_error,
                    abs(x - goal[0])
                )

                max_heading_error = max(
                    max_heading_error,
                    heading_change
                )

                if distance <= 0.06:
                    break

                if self.rear_blocked():
                    raise RuntimeError(
                        'Rear travel path blocked'
                    )

                if heading_change > 0.20:
                    raise RuntimeError(
                        'Excessive heading change'
                    )

                if y < goal[1] - 0.08:
                    raise RuntimeError(
                        'Reverse waypoint overshot'
                    )

                # Look backward along the entry
                # path toward the cross aisle.
                lookahead = max(
                    0.35, y - goal[1]
                )

                lookahead = min(
                    lookahead, 0.50
                )

                desired_yaw = math.atan2(
                    lookahead,
                    x - goal[0]
                )

                error = wrap(
                    desired_yaw - yaw
                )

                if abs(error) > 0.35:
                    raise RuntimeError(
                        'Unsafe reverse alignment'
                    )

                linear = -min(
                    0.25,
                    max(0.05, distance)
                )

                angular = clamp(
                    1.5 * error,
                    -0.25,
                    0.25
                )

                # Negative linear velocity.
                # No in-place rotation.
                self.command(linear, angular)

                if now - last_print >= 1.0:
                    print(
                        f'Position: ({x:.3f}, {y:.3f})'
                        f' | Remaining: {distance:.3f} m'
                        f' | Heading: '
                        f'{math.degrees(yaw):.2f} deg'
                    )

                    last_print = now

                time.sleep(0.02)

        finally:
            if rclpy.ok():
                self.stop()

        return (
            max_lateral_error,
            math.degrees(max_heading_error)
        )


def main():

    rclpy.init()
    node = ReverseTest()

    try:
        print('Waiting for sensors and ROS bridge...')

        deadline = time.monotonic() + 10.0

        while rclpy.ok() and (
            node.pose is None
            or not node.points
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

        planner = AStarPlanner(
            package / 'config/warehouse_layout.json'
        )

        pickup = planner.layout['locations']['pickup']
        entry = planner.layout['locations']['start']

        if math.dist(node.pose[:2], pickup) > 0.25:
            raise RuntimeError(
                'Robot must be at the pickup marker'
            )

        if abs(wrap(
            node.pose[2] - math.pi / 2
        )) > 0.15:
            raise RuntimeError(
                'Robot must face north'
            )

        # Reconstruct the entry route.
        entry_path = planner.plan(entry, pickup)

        reverse_path = entry_path[::-1]

        print('\nReverse path:')
        print(reverse_path)

        print('\nStarting reverse navigation...')

        started = time.monotonic()

        lateral_error, heading_change = (
            node.reverse_to(entry)
        )

        x, y, yaw = node.pose

        error = math.dist(
            (x, y), entry
        )

        print('\n' + '=' * 50)
        print('REVERSE NAVIGATION TEST RESULTS')
        print('=' * 50)

        print(
            f'Final position: ({x:.3f}, {y:.3f})'
        )

        print(
            f'Final heading: '
            f'{math.degrees(yaw):.2f} deg'
        )

        print(
            f'Goal error: {error:.3f} m'
        )

        print(
            f'Maximum lateral error: '
            f'{lateral_error:.3f} m'
        )

        print(
            f'Maximum heading change: '
            f'{heading_change:.2f} deg'
        )

        print(
            f'Wall-clock time: '
            f'{time.monotonic()-started:.2f} s'
        )

        success = (
            error <= 0.25
            and lateral_error <= 0.10
            and heading_change <= 12.0
        )

        print(
            'RESULT:',
            'PASS' if success else 'FAIL'
        )

    except (RuntimeError, KeyboardInterrupt) as exc:

        print(f'RESULT: FAIL - {exc}')

    finally:

        if rclpy.ok():
            node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
