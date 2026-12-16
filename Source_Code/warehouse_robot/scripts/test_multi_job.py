import csv
import math
import time

import rclpy

from test_localized_delivery import LocalizedDelivery
from test_navigation import package
from test_delivery import State

from warehouse_robot.astar_planner import corners
from warehouse_robot.job_scheduler import (
    DeliveryJob,
    JobScheduler
)


class MultiJobDelivery(LocalizedDelivery):

    def __init__(self):

        super().__init__('B')

        self.scheduler = JobScheduler()
        self.batch_start = None
        self.return_started = None
        self.execution_order = []

        self.requests = [
            DeliveryJob('J01', 'A', 3, 11.0, 0.0),
            DeliveryJob('J02', 'B', 2, 8.25, 0.0),
            DeliveryJob('J03', 'C', 1, 8.25, 10.0)
        ]

        self.total_jobs = len(self.requests)
        self.released = set()

    def elapsed(self):

        return self.sim_time - self.batch_start

    def release_jobs(self):

        if self.batch_start is None:
            return

        for job in self.requests:

            if job.job_id in self.released:
                continue

            if job.arrival_time <= self.elapsed():

                self.scheduler.submit(job)
                self.released.add(job.job_id)

                print(
                    f'\n[SCHEDULER] New request: '
                    f'{job.job_id}'
                    f' | Station {job.station}'
                    f' | Priority {job.priority}'
                    f' | Time: {self.elapsed():.2f} s'
                )

                if self.scheduler.active:

                    print(
                        f'[SCHEDULER] Active job '
                        f'{self.scheduler.active.job_id} '
                        f'will not be interrupted.'
                    )

    def check_sensors(self):

        super().check_sensors()

        if self.return_started is not None:

            if self.sim_time - self.return_started >= 60.0:

                raise RuntimeError(
                    'Return-to-start timeout'
                )

        self.release_jobs()

    def configure_job(self, job):

        if self.loaded:
            raise RuntimeError(
                'Previous payload still loaded'
            )

        self.station_name = job.station

        self.station = self.planner.layout[
            'locations'
        ][f'station_{job.station.lower()}']

        self.backup_required = (
            job.station in ('A', 'C')
        )

        self.pickup_error = None
        self.backup_error = None
        self.delivery_error = None

        self.loading_time = 0.0
        self.unloading_time = 0.0
        self.planned_distance = 0.0

        self.mission_start = None

    def return_to_start(self):

        if self.loaded:
            raise RuntimeError(
                'Cannot return with undelivered payload'
            )

        self.mission_start = None
        self.return_started = self.sim_time

        print('\n[SCHEDULER] RETURN_TO_START')
        print(f'Returning from Station {self.station_name}')

        if self.station_name == 'A':

            anchors = [
                tuple(self.station),
                (-2.75, 0.0),
                tuple(self.start)
            ]

        elif self.station_name == 'B':

            anchors = [
                tuple(self.station),
                (2.75, 0.0),
                tuple(self.start)
            ]

        else:

            anchors = [
                tuple(self.station),
                tuple(self.start)
            ]

        for a, b in zip(anchors, anchors[1:]):

            path = self.planner.plan(a, b)

            if not path:
                raise RuntimeError(
                    'Return route unavailable'
                )

            if corners(path) != [a, b]:
                raise RuntimeError(
                    'Unexpected return route geometry'
                )

            self.check_sensors()
            self.check_turn_clearance()

            print(f'Return waypoint: {b}')

            self.navigate(b)
            self.verify_goal(b)

        self.stop()
        self.verify_goal(self.start)

        duration = self.sim_time - self.return_started

        self.return_started = None

        print(
            f'[SCHEDULER] Return complete'
            f' | Duration: {duration:.2f} s'
        )

    def execute_batch(self):

        self.batch_start = self.sim_time

        print('\nSTARTING MULTI-JOB DELIVERY TEST')

        self.release_jobs()

        while len(self.scheduler.completed) < self.total_jobs:

            self.check_sensors()

            job = self.scheduler.dispatch(
                self.elapsed()
            )

            if job is None:

                self.command()

                rclpy.spin_once(
                    self, timeout_sec=0.05
                )

                continue

            self.configure_job(job)

            self.execution_order.append(job.station)

            print('\n' + '=' * 55)

            print(
                f'[SCHEDULER] DISPATCH {job.job_id}'
                f' | Station {job.station}'
                f' | Priority {job.priority}'
            )

            print('=' * 55)

            # Execute the verified physical delivery FSM.
            self.execute_delivery()

            if (
                self.state != State.COMPLETE
                or self.loaded
                or self.payload_state != 'detached'
            ):

                raise RuntimeError(
                    'Delivery did not complete correctly'
                )

            result = self.scheduler.finish(
                self.elapsed(),
                success=True
            )

            print(
                f'\n[SCHEDULER] COMPLETED {job.job_id}'
                f' | Queue wait: '
                f'{result["queue_wait"]:.2f} s'
                f' | Execution: '
                f'{result["execution_time"]:.2f} s'
                f' | Turnaround: '
                f'{result["turnaround_time"]:.2f} s'
            )

            self.mission_start = None

            # Reposition only if more jobs remain.
            if len(self.scheduler.completed) < self.total_jobs:

                self.return_to_start()

        self.stop()

        print('\n' + '=' * 55)
        print('MULTI-JOB TEST RESULTS')
        print('=' * 55)

        print('Execution order:', self.execution_order)

        print(
            f'Completed jobs: '
            f'{len(self.scheduler.completed)}'
            f'/{self.total_jobs}'
        )

        print(
            f'Failed jobs: '
            f'{len(self.scheduler.failed)}'
        )

        print(
            f'Total batch simulation time: '
            f'{self.elapsed():.2f} s'
        )

        print(f'Final load flag: {self.loaded}')

        print(
            f'Final payload state: '
            f'{self.payload_state}'
        )

        success = (
            self.execution_order == ['B', 'C', 'A']
            and len(self.scheduler.completed)
            == self.total_jobs
            and not self.scheduler.failed
            and not self.loaded
        )

        print(
            'BATCH RESULT:',
            'PASS' if success else 'FAIL'
        )

        return success

    def save_results(self):

        filename = (
            package / 'results/multi_job_results.csv'
        )

        fields = [
            'job_id',
            'station',
            'priority',
            'arrival_time',
            'start_time',
            'finish_time',
            'queue_wait',
            'execution_time',
            'turnaround_time',
            'success'
        ]

        with filename.open('w', newline='') as file:

            writer = csv.DictWriter(
                file, fieldnames=fields
            )

            writer.writeheader()

            writer.writerows(
                self.scheduler.completed
                + self.scheduler.failed
            )

        print(f'CSV saved: {filename}')


def main():

    rclpy.init()

    node = MultiJobDelivery()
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

        success = node.execute_batch()

    except (RuntimeError, KeyboardInterrupt) as exc:

        node.state = State.FAILED

        if node.scheduler.active is not None:

            node.scheduler.finish(
                node.elapsed(),
                success=False
            )

        print(f'\nBATCH RESULT: FAIL - {exc}')

        print(
            'Completed jobs before failure:',
            len(node.scheduler.completed)
        )

    finally:

        if rclpy.ok():
            node.stop()

        node.save_results()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
