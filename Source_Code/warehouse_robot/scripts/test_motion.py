import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class MotionTest(Node):

    def __init__(self):
        super().__init__('motion_test')

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        self.pose = None
        self.last_odom = 0.0

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        self.pose = (p.x, p.y, yaw)
        self.last_odom = time.monotonic()

    def command(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.publisher.publish(msg)

    def stop(self):
        for _ in range(15):
            self.command()
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.02)

    def show_pose(self, label):
        x, y, yaw = self.pose

        print(
            f'{label}: '
            f'x={x:.3f} m, '
            f'y={y:.3f} m, '
            f'yaw={math.degrees(yaw):.2f} deg'
        )

    def move(self, distance):
        x0, y0, yaw0 = self.pose
        direction = 1 if distance > 0 else -1
        deadline = time.monotonic() + 12.0

        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)

                if time.monotonic() > deadline:
                    raise RuntimeError('Movement timeout')

                if time.monotonic() - self.last_odom > 0.5:
                    raise RuntimeError('Odometry data stale')

                x, y, _ = self.pose

                traveled = direction * (
                    (x - x0) * math.cos(yaw0)
                    + (y - y0) * math.sin(yaw0)
                )

                remaining = abs(distance) - traveled

                if remaining <= 0.01:
                    break

                speed = min(
                    0.30, max(0.05, remaining)
                )

                self.command(direction * speed)

        finally:
            self.stop()

    def turn(self, angle_deg):
        target = math.radians(angle_deg)
        previous = self.pose[2]
        rotated = 0.0
        deadline = time.monotonic() + 12.0

        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)

                if time.monotonic() > deadline:
                    raise RuntimeError('Rotation timeout')

                if time.monotonic() - self.last_odom > 0.5:
                    raise RuntimeError('Odometry data stale')

                current = self.pose[2]
                delta = current - previous

                rotated += math.atan2(
                    math.sin(delta), math.cos(delta)
                )

                previous = current
                remaining = target - rotated

                if abs(remaining) <= math.radians(1):
                    break

                speed = max(
                    -0.8, min(0.8, 2.0 * remaining)
                )

                self.command(0.0, speed)

        finally:
            self.stop()


def main():
    rclpy.init()
    node = MotionTest()

    try:
        print('Waiting for odometry and ROS bridge...')

        deadline = time.monotonic() + 10.0

        while rclpy.ok() and (
            node.pose is None
            or node.publisher.get_subscription_count() == 0
        ):
            if time.monotonic() > deadline:
                raise RuntimeError('ROS connection timeout')

            rclpy.spin_once(node, timeout_sec=0.1)

        node.stop()

        x, y, yaw = node.pose

        if math.hypot(x, y) > 0.1 or abs(yaw) > 0.1:
            raise RuntimeError(
                'Restart Gazebo before running this test'
            )

        node.show_pose('Initial position')

        print('\nTEST 1: Forward 0.60 m')
        node.move(0.60)
        node.show_pose('After forward')

        print('\nTEST 2: Reverse 0.60 m')
        node.move(-0.60)
        node.show_pose('After reverse')

        print('\nTEST 3: Turn 90 degrees')
        node.turn(90)
        node.show_pose('After rotation')

        print('\nMotion tests finished.')

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
