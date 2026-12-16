import argparse
import math
import time
from collections import deque

import numpy as np
import rclpy

from test_multistation import MultiStationDelivery
from test_delivery import State
from test_navigation import package, wrap

from warehouse_robot.localization import ScanMatcher


class LocalizedDelivery(MultiStationDelivery):

    def __init__(self, station_name):

        super().__init__(station_name)

        self.matcher = ScanMatcher(
            package / 'config/warehouse_layout.json'
        )

        self.raw_pose = None
        self.odom_history = deque(maxlen=80)
        self.pending_scans = deque(maxlen=30)
        self.received_scans = 0
        self.latest_scan_stamp = None

        # Transformation from odometry to map.
        self.offset = (0.0, 0.0, 0.0)

        self.last_match_stamp = -math.inf
        self.last_match_wall = 0.0

        self.match_count = 0
        self.rejected_matches = 0
        self.max_correction = 0.0
        self.total_match_runtime = 0.0
        self.last_residual = None

    @staticmethod
    def stamp_seconds(msg):

        stamp = msg.header.stamp

        return stamp.sec + stamp.nanosec * 1e-9

    def corrected_pose(self, raw):

        x, y, yaw = raw
        tx, ty, theta = self.offset

        c = math.cos(theta)
        s = math.sin(theta)

        return (
            tx + c*x - s*y,
            ty + s*x + c*y,
            wrap(yaw + theta)
        )

    def odom_callback(self, msg):

        # Decode the original wheel odometry.
        super().odom_callback(msg)

        self.raw_pose = self.pose

        stamp = self.stamp_seconds(msg)

        self.odom_history.append(
            (stamp, self.raw_pose)
        )

        self.pose = self.corrected_pose(
            self.raw_pose
        )

        self.process_scan()

    def scan_callback(self, msg):

        # Reuse the existing LiDAR processing.
        super().scan_callback(msg)

        stamp = self.stamp_seconds(msg)

        if stamp - self.last_match_stamp < 0.25:
            return

        if len(self.points) < 60:
            return

        self.received_scans += 1
        self.latest_scan_stamp = stamp

        self.pending_scans.append(
            (
                stamp,
                np.asarray(self.points, dtype=float)
            )
        )

        self.process_scan()

    def odometry_at(self, stamp):

        history = list(self.odom_history)

        if not history:
            return None

        if stamp < history[0][0]:
            return None

        if stamp > history[-1][0]:
            return None

        if stamp == history[-1][0]:
            return history[-1][1]

        for a, b in zip(history, history[1:]):

            t0, p0 = a
            t1, p1 = b

            if t0 <= stamp <= t1 and t1 > t0:

                alpha = (
                    (stamp - t0) / (t1 - t0)
                )

                return (
                    p0[0] + alpha*(p1[0]-p0[0]),
                    p0[1] + alpha*(p1[1]-p0[1]),
                    wrap(
                        p0[2]
                        + alpha*wrap(p1[2]-p0[2])
                    )
                )

        return None

    def process_scan(self):

        if not self.pending_scans:
            return

        if self.raw_pose is None:
            return

        # Remove scans that are outdated or too old
        # for the available odometry history.
        while self.pending_scans:

            stamp, points = self.pending_scans[0]

            if (
                stamp <= self.last_match_stamp
                or stamp < self.odom_history[0][0]
            ):
                self.pending_scans.popleft()
            else:
                break

        selected = None

        # Select the newest scan with synchronized
        # odometry, retaining newer unmatched scans.
        for stamp, points in reversed(
            self.pending_scans
        ):

            if stamp - self.last_match_stamp < 0.25:
                continue

            raw = self.odometry_at(stamp)

            if raw is not None:
                selected = (stamp, points, raw)
                break

        if selected is None:
            return

        stamp, points, raw = selected

        while (
            self.pending_scans
            and self.pending_scans[0][0] <= stamp
        ):
            self.pending_scans.popleft()

        self.last_match_stamp = stamp

        # Predict the map pose at the LiDAR timestamp.
        prior = self.corrected_pose(raw)

        points = points[::2]

        started = time.monotonic()

        # Small search around the predicted pose.
        corrected, score = self.matcher.search(
            points,
            prior,
            xy_step=0.05,
            xy_n=3,
            angle_step=2.0,
            angle_n=3
        )

        # Refine the estimate.
        corrected, score = self.matcher.search(
            points,
            corrected,
            xy_step=0.01,
            xy_n=3,
            angle_step=0.5,
            angle_n=3
        )

        runtime = time.monotonic() - started
        residual = math.sqrt(score)

        if residual > 0.08:

            self.rejected_matches += 1

            print(
                f'[LOCALIZATION] Rejected scan '
                f'| Residual: {residual:.3f} m'
            )

            return

        x, y, yaw = corrected
        ox, oy, oyaw = raw

        theta = wrap(yaw - oyaw)

        c = math.cos(theta)
        s = math.sin(theta)

        # Update the odometry-to-map transformation.
        self.offset = (
            x - c*ox + s*oy,
            y - s*ox - c*oy,
            theta
        )

        self.pose = self.corrected_pose(
            self.raw_pose
        )

        correction = math.dist(
            corrected[:2],
            prior[:2]
        )

        total_offset = math.dist(
            self.pose[:2],
            self.raw_pose[:2]
        )

        self.max_correction = max(
            self.max_correction,
            total_offset
        )

        self.match_count += 1
        self.last_match_wall = time.monotonic()
        self.last_residual = residual
        self.total_match_runtime += runtime

        if (
            self.match_count == 1
            or self.match_count % 8 == 0
            or correction > 0.05
        ):

            print(
                f'[LOCALIZATION] '
                f'Map: ({self.pose[0]:.3f}, '
                f'{self.pose[1]:.3f})'
                f' | Odom offset: {total_offset:.3f} m'
                f' | Residual: {residual:.3f} m'
                f' | Runtime: {runtime:.3f} s'
            )

    def check_sensors(self):

        super().check_sensors()

        if self.match_count == 0:
            raise RuntimeError(
                'Localization not initialized'
            )

        if time.monotonic() - self.last_match_wall > 2.0:

            print('\n[LOCALIZATION DIAGNOSTIC]')
            print(f'Accepted matches: {self.match_count}')
            print(f'Rejected matches: {self.rejected_matches}')
            print(f'Eligible scans received: {self.received_scans}')
            print(f'Pending scans: {len(self.pending_scans)}')
            print(f'Latest scan stamp: {self.latest_scan_stamp}')
            print(f'Last processed stamp: {self.last_match_stamp}')
            print(f'Current simulation time: {self.sim_time}')

            if self.odom_history:
                print(
                    f'Oldest odometry stamp: '
                    f'{self.odom_history[0][0]}'
                )
                print(
                    f'Latest odometry stamp: '
                    f'{self.odom_history[-1][0]}'
                )

            print(
                f'Last scan age: '
                f'{time.monotonic()-self.last_scan:.3f} s'
            )

            print(
                f'Last odometry age: '
                f'{time.monotonic()-self.last_odom:.3f} s'
            )

            raise RuntimeError(
                'No recent valid localization update'
            )

    def print_results(self):

        super().print_results()

        print('\nLOCALIZATION STATISTICS')

        print(
            f'Accepted scan matches: '
            f'{self.match_count}'
        )

        print(
            f'Rejected scan matches: '
            f'{self.rejected_matches}'
        )

        print(
            f'Maximum odometry correction: '
            f'{self.max_correction:.3f} m'
        )

        if self.match_count:

            mean_runtime = (
                self.total_match_runtime
                / self.match_count
            )

            print(
                f'Average matching runtime: '
                f'{mean_runtime:.3f} s'
            )

        if self.last_residual is not None:

            print(
                f'Final map residual: '
                f'{self.last_residual:.4f} m'
            )

        if self.raw_pose is not None:

            print(
                f'Final raw odometry: '
                f'({self.raw_pose[0]:.3f}, '
                f'{self.raw_pose[1]:.3f})'
            )

            print(
                f'Final corrected position: '
                f'({self.pose[0]:.3f}, '
                f'{self.pose[1]:.3f})'
            )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        '--station',
        required=True,
        choices=['A', 'B', 'C']
    )

    args = parser.parse_args()

    rclpy.init()
    node = LocalizedDelivery(args.station)

    try:

        print(
            'Waiting for sensors, payload bridge '
            'and localization...'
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

        print('Continuous localization initialized.')

        node.execute_delivery()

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
