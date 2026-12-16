import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package))

from warehouse_robot.astar_planner import AStarPlanner, corners


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    return max(low, min(high, value))


class NavigationTest(Node):

    def __init__(self):
        super().__init__('navigation_test')

        self.pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        self.create_subscription(
            LaserScan, '/scan', self.scan_callback,
            qos_profile_sensor_data
        )

        self.pose = None
        self.points = []
        self.last_odom = 0.0
        self.last_scan = 0.0

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        self.pose = (p.x, p.y, yaw)
        self.last_odom = time.monotonic()

    def scan_callback(self, msg):
        points = []

        for i, r in enumerate(msg.ranges):

            if not math.isfinite(r):
                continue

            if not msg.range_min <= r <= msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            # Transform LiDAR readings to robot coordinates.
            # The LiDAR is 0.10 m ahead of the robot center.
            x = 0.10 + r * math.cos(angle)
            y = r * math.sin(angle)

            points.append((x, y))

        self.points = points
        self.last_scan = time.monotonic()

    def command(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.pub.publish(msg)

    def stop(self):
        for _ in range(10):
            self.command()
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.02)

    def check_sensors(self):
        now = time.monotonic()

        if now - self.last_odom > 0.5:
            raise RuntimeError('Odometry data stale')

        if now - self.last_scan > 0.5:
            raise RuntimeError('LiDAR data stale')

        if not self.points:
            raise RuntimeError('No valid LiDAR points')

    def front_blocked(self):
        return any(
            0.0 < x <= 0.45 and abs(y) <= 0.30
            for x, y in self.points
        )

    def potential_field(self, goal):
        x, y, yaw = self.pose

        dx = goal[0] - x
        dy = goal[1] - y

        distance = math.hypot(dx, dy)

        # Attractive force in robot coordinates.
        heading = wrap(math.atan2(dy, dx) - yaw)

        fx = math.cos(heading)
        fy = math.sin(heading)

        # Repulsive force from nearby LiDAR points.
        rx = 0.0
        ry = 0.0
        count = 0

        influence = 0.75
        gain = 0.08

        for px, py in self.points:
            d = math.hypot(px, py)

            if 0.05 < d < influence:

                magnitude = gain * (
                    1.0/d - 1.0/influence
                ) / (d*d)

                rx -= magnitude * px/d
                ry -= magnitude * py/d
                count += 1

        if count:
            fx += rx / count
            fy += ry / count

        desired_heading = math.atan2(fy, fx)

        return distance, desired_heading

    def navigate(self, goal, aligned=False):
        deadline = time.monotonic() + 35.0
        last_print = 0.0

        try:
            while rclpy.ok():

                rclpy.spin_once(self, timeout_sec=0.05)

                now = time.monotonic()

                if now > deadline:
                    raise RuntimeError('Navigation timeout')

                self.check_sensors()

                x, y, yaw = self.pose

                distance = math.hypot(
                    goal[0] - x, goal[1] - y
                )

                if distance <= 0.06:
                    break

                heading = math.atan2(
                    goal[1] - y, goal[0] - x
                )

                error = wrap(heading - yaw)

                # Align before entering the narrow aisle.
                if not aligned:

                    if abs(error) <= 0.03:
                        self.command()
                        aligned = True
                        print('Alignment complete')

                    else:
                        if any(
                            math.hypot(px, py) < 0.32
                            for px, py in self.points
                        ):
                            raise RuntimeError(
                                'Insufficient turning clearance'
                            )

                        self.command(
                            0.0,
                            clamp(2.0*error, -0.8, 0.8)
                        )

                else:

                    if self.front_blocked():
                        raise RuntimeError(
                            'Obstacle in forward travel path'
                        )

                    distance, error = self.potential_field(goal)

                    if abs(error) > 0.35:
                        raise RuntimeError(
                            'Excessive heading deviation'
                        )

                    linear = min(
                        0.35, max(0.06, distance)
                    )

                    angular = clamp(
                        1.5 * error, -0.35, 0.35
                    )

                    self.command(linear, angular)

                if now - last_print >= 1.0:
                    print(
                        f'Position: ({x:.3f}, {y:.3f}) | '
                        f'Remaining: {distance:.3f} m'
                    )
                    last_print = now

                time.sleep(0.02)

        finally:
            if rclpy.ok():
                self.stop()


def main():
    rclpy.init()
    node = NavigationTest()

    try:
        print('Waiting for sensors and ROS bridge...')

        deadline = time.monotonic() + 10.0

        while rclpy.ok() and (
            node.pose is None
            or not node.points
            or node.pub.get_subscription_count() == 0
        ):

            if time.monotonic() > deadline:
                raise RuntimeError('Connection timeout')

            rclpy.spin_once(node, timeout_sec=0.1)

        node.stop()

        planner = AStarPlanner(
            package / 'config/warehouse_layout.json'
        )

        start = planner.layout['locations']['start']
        goal = planner.layout['locations']['pickup']

        if math.dist(node.pose[:2], start) > 0.10:
            raise RuntimeError('Restart Gazebo first')

        path = planner.plan(start, goal)

        waypoints = corners(path)

        if len(waypoints) != 2:
            raise RuntimeError(
                'Expected a direct two-waypoint route'
            )

        print('\nA* route:', waypoints)
        print(f'Planned distance: {planner.length(path):.2f} m')

        print('\nStarting autonomous navigation...\n')

        started = time.monotonic()

        node.navigate(waypoints[-1])

        x, y, yaw = node.pose
        error = math.hypot(goal[0]-x, goal[1]-y)

        print('\n' + '='*50)
        print('NAVIGATION TEST RESULTS')
        print('='*50)
        print(f'Final position: ({x:.3f}, {y:.3f})')
        print(f'Final heading: {math.degrees(yaw):.2f} deg')
        print(f'Goal error: {error:.3f} m')
        print(f'Wall-clock time: {time.monotonic()-started:.2f} s')
        print('RESULT:', 'PASS' if error <= 0.25 else 'FAIL')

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
