import math
import re
import subprocess
import time

import rclpy

from std_msgs.msg import Empty, String

from test_delivery import DeliveryTest, State
from test_navigation import package


class DynamicDelivery(DeliveryTest):

    def __init__(self):
        super().__init__()

        self.payload_state = None

        self.attach_pub = self.create_publisher(
            Empty, '/payload/attach', 10
        )

        self.detach_pub = self.create_publisher(
            Empty, '/payload/detach', 10
        )

        self.create_subscription(
            String,
            '/payload/state',
            self.payload_callback,
            10
        )

    def payload_callback(self, msg):

        self.payload_state = msg.data

        print(
            f'[PAYLOAD] Gazebo reports: {msg.data}'
        )

    def gazebo_service(self, service, request_type, request):

        command = [
            'gz', 'service',
            '-s', f'/world/warehouse/{service}',
            '--reqtype', request_type,
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000',
            '--req', request
        ]

        process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True
        )

        deadline = time.monotonic() + 6.0

        try:

            while process.poll() is None:

                rclpy.spin_once(
                    self, timeout_sec=0.05
                )

                self.command()
                self.check_sensors()

                if time.monotonic() > deadline:
                    raise RuntimeError(
                        f'Gazebo {service} timeout'
                    )

            output, _ = process.communicate()

        finally:

            if process.poll() is None:
                process.kill()
                process.communicate()

        if (
            process.returncode != 0
            or not re.search(
                r'data:\s*true', output
            )
        ):

            raise RuntimeError(
                f'Gazebo {service} failed: {output}'
            )

        print(f'[GAZEBO] {service}: accepted')

    def wait_for_payload(self, expected, publisher):

        deadline = time.monotonic() + 5.0

        while rclpy.ok():

            rclpy.spin_once(
                self, timeout_sec=0.05
            )

            self.command()
            self.check_sensors()

            if self.payload_state == expected:
                return

            if time.monotonic() > deadline:
                raise RuntimeError(
                    f'Payload did not become {expected}'
                )

            publisher.publish(Empty())

            time.sleep(0.05)

        raise RuntimeError(
            'Payload operation interrupted'
        )

    def attach_payload(self):

        self.stop()
        self.check_sensors()
        self.verify_goal(self.pickup)

        x, y, yaw = self.pose

        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        payload_file = (
            package / 'worlds/payload.sdf'
        )

        # Place the payload on the stationary robot
        # using odometry and known chassis geometry.
        request = (
            f'sdf_filename: "{payload_file}" '
            'name: "delivery_payload" '
            'allow_renaming: false '
            'pose { '
            f'position {{ x: {x} y: {y} z: 0.265 }} '
            f'orientation {{ z: {qz} w: {qw} }} '
            '}'
        )

        self.payload_state = None

        print('[PAYLOAD] Creating physical load')

        self.gazebo_service(
            'create',
            'gz.msgs.EntityFactory',
            request
        )

        self.wait_for_payload(
            'attached',
            self.attach_pub
        )

        self.stop()

        print('[PAYLOAD] Attachment confirmed')

    def detach_payload(self):

        self.stop()
        self.check_sensors()
        self.verify_goal(self.station)

        if self.payload_state != 'attached':
            raise RuntimeError(
                'Payload attachment not confirmed'
            )

        print('[PAYLOAD] Releasing physical load')

        self.wait_for_payload(
            'detached',
            self.detach_pub
        )

        self.gazebo_service(
            'remove',
            'gz.msgs.Entity',
            'name: "delivery_payload" type: MODEL'
        )

        self.stop()

        print('[PAYLOAD] Unloading confirmed')

    def stationary_wait(self, duration, goal):

        elapsed = super().stationary_wait(
            duration, goal
        )

        if self.state == State.LOAD:

            self.attach_payload()

        elif self.state == State.UNLOAD:

            self.detach_payload()

        return elapsed


def main():

    rclpy.init()
    node = DynamicDelivery()

    try:

        print('Waiting for sensors and payload bridge...')

        deadline = time.monotonic() + 15.0

        while rclpy.ok() and (
            node.pose is None
            or not node.points
            or node.sim_time is None
            or node.pub.get_subscription_count() == 0
            or node.attach_pub.get_subscription_count() == 0
            or node.detach_pub.get_subscription_count() == 0
            or node.count_publishers('/payload/state') == 0
        ):

            if time.monotonic() > deadline:
                raise RuntimeError(
                    'ROS connection timeout'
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

        print(
            f'Final physical payload state: '
            f'{node.payload_state}'
        )

    except (RuntimeError, KeyboardInterrupt) as exc:

        node.transition(State.FAILED)

        print(f'RESULT: FAIL - {exc}')

    finally:

        if rclpy.ok():
            node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
