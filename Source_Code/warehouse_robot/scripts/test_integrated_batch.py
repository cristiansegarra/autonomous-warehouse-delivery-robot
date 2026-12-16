"""Integration trial: priority jobs, moving traffic, recovery and safe hold.

Uses the already validated Phase 9/10 controllers. Traffic is scripted
independently of navigation, and the external experiment runner monitors contacts.
"""
import csv
import math
import time
from concurrent.futures import ThreadPoolExecutor

import rclpy

from test_delivery import State
from test_navigation import package
from test_multi_job import MultiJobDelivery
from test_persistent_blockage import RecoveryDelivery, RecoveryState
from test_both_blocked import BothBlockedDelivery
from warehouse_robot.astar_planner import corners
from warehouse_robot.job_scheduler import DeliveryJob, JobScheduler
from warehouse_robot.scripted_traffic import ScriptedTraffic


class IntegratedBatch(RecoveryDelivery):
    # Reuse the existing batch methods; their implementations do not call super().
    elapsed = MultiJobDelivery.elapsed
    release_jobs = MultiJobDelivery.release_jobs
    return_to_start = MultiJobDelivery.return_to_start
    execute_batch = MultiJobDelivery.execute_batch
    safe_hold = BothBlockedDelivery.safe_hold

    def __init__(self):
        super().__init__()
        self.matcher.trim_fraction = 0.20
        self.matcher.min_inlier_fraction = 0.75
        self.matcher.inlier_tolerance = 0.12
        self.mission_limit = 110.0
        self.scheduler = JobScheduler()
        self.batch_start = None
        self.return_started = None
        self.execution_order = []
        self.requests = [
            DeliveryJob('J01', 'A', 3, 11.0, 0.0),
            DeliveryJob('J02', 'B', 2, 8.25, 0.0),
            DeliveryJob('J03', 'C', 1, 8.25, 10.0),
        ]
        self.total_jobs = len(self.requests)
        self.released = set()
        self.traffic = ScriptedTraffic()
        self.traffic_executor = ThreadPoolExecutor(max_workers=1)
        self.traffic_future = None
        self.forklift_y = 1.75
        self.next_update = 2.0
        self.pending_y = None
        self.motion_records = []
        self.job_metrics = []
        self.hold_duration = 0.0
        self.hold_max_displacement = 0.0
        self.hold_max_rotation = 0.0
        self.hold_initial_pose = None

    def update_traffic(self):
        # Predetermined movement relative to the batch clock, not the robot state.
        if self.batch_start is None:
            return
        now = self.elapsed()
        if self.traffic_future is not None:
            if not self.traffic_future.done():
                return
            self.traffic_future.result()
            self.traffic_future = None
            self.forklift_y = self.pending_y
            self.motion_records.append({
                'step': len(self.motion_records) + 1,
                'batch_time_s': now,
                'commanded_y_m': self.forklift_y,
            })
            if len(self.motion_records) % 10 == 0 or self.forklift_y >= 4.5:
                print(f'[TRAFFIC] Forklift y={self.forklift_y:.2f} | Batch time={now:.2f} s')
        if self.forklift_y >= 4.5 or now < self.next_update:
            return
        self.pending_y = min(4.5, round(self.forklift_y + 0.05, 6))
        self.next_update = now + 0.10
        self.traffic_future = self.traffic_executor.submit(
            self.traffic.set_pose, 'forklift_1', 0.0, self.pending_y, math.pi / 2
        )

    def check_sensors(self):
        super().check_sensors()
        if self.return_started is not None and self.sim_time - self.return_started >= 60.0:
            raise RuntimeError('Return-to-start timeout')
        self.release_jobs()
        self.update_traffic()

    def configure_job(self, job):
        MultiJobDelivery.configure_job(self, job)
        self.wait_count = 0
        self.wait_duration = 0.0
        self.wait_max_displacement = 0.0
        self.replan_count = 0
        self.recovery_backups = 0
        self.blocked_segments = []
        self.alternative_waypoints = []
        self.last_pickup_scan = None
        self.last_pickup_check_wall = None
        self.pickup_scans_checked = 0
        self.hold_duration = 0.0
        self.hold_max_displacement = 0.0
        self.hold_max_rotation = 0.0

    def wait_at(self, goal, limit):
        # Parent method stores the most recent wait duration; accumulate per job.
        previous = self.wait_duration
        self.wait_duration = 0.0
        self.wait_limit = limit
        try:
            return self.wait_for_clearance(goal)
        finally:
            self.wait_duration += previous

    def observed_segments(self):
        segments = []
        for exit_point, direction in ((self.north, 1), (self.south, -1)):
            result = self.inspect_route(exit_point)
            if not result['blocked']:
                continue
            if not math.isfinite(result['nearest']):
                raise RuntimeError('Invalid blockage range')
            surface = self.pose[1] + direction * result['nearest']
            if direction == 1:
                segments.append((surface - 0.05, self.north[1]))
            else:
                segments.append((self.south[1], surface + 0.05))
        return segments

    def execute_delivery(self):
        self.mission_start = self.sim_time
        self.transition(State.IDLE)
        pickup_path = self.planner.plan(self.start, self.pickup)
        preferred = self.make_route()
        if not pickup_path or not preferred:
            raise RuntimeError('Initial route unavailable')
        pickup_distance = self.planner.length(pickup_path)
        self.original_distance = pickup_distance + self.loaded_planner.length(preferred)
        self.planned_distance = self.original_distance
        route = corners(preferred)
        print(f'[MISSION] Station {self.station_name} | Preferred route: {route}')

        # Initial temporary blockage is handled before entering the narrow aisle.
        clear, _ = self.wait_at(self.pickup, 12.0)
        if not clear:
            raise RuntimeError('Pickup route remained blocked; stopped outside aisle')
        self.transition(State.NAVIGATE_TO_PICKUP)
        self.check_turn_clearance()
        for waypoint in corners(pickup_path)[1:]:
            self.navigate(waypoint)
        self.pickup_error = self.verify_goal(self.pickup)
        self.transition(State.LOAD)
        self.loading_time = self.stationary_wait(2.0, self.pickup)
        self.loaded = True
        self.verify_goal(self.pickup)
        print('Physical loading complete')

        # Select and inspect the planned aisle exit while stationary.
        preferred_exit = route[1]
        if preferred_exit not in (self.north, self.south):
            raise RuntimeError('Unexpected initial delivery exit')
        clear, _ = self.wait_at(preferred_exit, 5.0)
        recovery = not clear
        if recovery:
            self.blocked_segments = self.observed_segments()
            print('[MAP] Closed aisle segments:', self.blocked_segments)
            preview = self.safe_planner.plan(
                self.pose[:2], self.station, blocked_segments=self.blocked_segments
            )
            if not preview:
                print('[A*] No feasible route; entering SAFE_HOLD')
                self.safe_hold()
                # A safe stop is not a completed delivery. Halt the batch.
                raise RuntimeError('Delivery deferred after bounded SAFE_HOLD')
            route = corners(preview)
            if len(route) < 2 or route[1] not in (self.north, self.south):
                raise RuntimeError('Alternative lacks a designated aisle exit')
            print('[RECOVERY] Feasible alternative:', route)
            self.planned_distance = pickup_distance + self.safe_planner.length(preview)

        exit_point = route[1]
        if self.inspect_route(exit_point)['blocked']:
            raise RuntimeError('Selected exit blocked before motion')
        self.backup_required = exit_point == self.south
        if self.backup_required:
            self.transition(State.BACKUP)
            if recovery:
                self.recovery_backups += 1
            self.reverse_to(self.south)
            self.backup_error = self.verify_goal(self.south)
            self.stop()
            if recovery:
                self.transition(RecoveryState.REPLAN)
                self.check_sensors()
                alternative = self.safe_planner.plan(
                    self.pose[:2], self.station, blocked_segments=self.blocked_segments
                )
                if not alternative:
                    raise RuntimeError('No safe route after backup')
                self.alternative_waypoints = corners(alternative)
                self.replan_count += 1
                print('[REPLAN] Alternative route:', self.alternative_waypoints)
                self.follow_route(self.alternative_waypoints[1:])
            else:
                self.follow_route(route[2:])
        else:
            if recovery:
                self.transition(RecoveryState.REPLAN)
                self.replan_count += 1
                self.alternative_waypoints = route
                print('[REPLAN] Alternative route:', route)
            self.follow_route(route[1:], aligned_first=True)

        self.delivery_error = self.verify_goal(self.station)
        self.transition(State.UNLOAD)
        self.unloading_time = self.stationary_wait(2.0, self.station)
        self.loaded = False
        if self.payload_state != 'detached':
            raise RuntimeError('Physical unloading not confirmed')
        self.transition(State.COMPLETE)
        self.stop()
        self.print_results()
        self.job_metrics.append({
            'job_id': self.scheduler.active.job_id,
            'station': self.station_name,
            'wait_count': self.wait_count,
            'wait_s': self.wait_duration,
            'replans': self.replan_count,
            'recovery_backups': self.recovery_backups,
            'original_planned_m': self.original_distance,
            'revised_planned_m': self.planned_distance,
            'estimated_delivery_error_m': self.delivery_error,
            'mission_sim_s': self.sim_time - self.mission_start,
        })
        print('[INTEGRATION] Job metrics:', self.job_metrics[-1])

    def save_integrated_results(self):
        jobs = self.scheduler.completed + self.scheduler.failed
        by_id = {r['job_id']: r for r in self.job_metrics}
        fields = ['job_id', 'station', 'priority', 'arrival_time', 'start_time',
                  'finish_time', 'queue_wait', 'execution_time', 'turnaround_time', 'success',
                  'wait_count', 'wait_s', 'replans', 'recovery_backups',
                  'original_planned_m', 'revised_planned_m', 'estimated_delivery_error_m', 'mission_sim_s']
        with (package / 'results/integrated_batch_jobs.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            for job in jobs:
                writer.writerow({**job, **by_id.get(job['job_id'], {})})
        with (package / 'results/integrated_batch_traffic.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=['step', 'batch_time_s', 'commanded_y_m'])
            writer.writeheader()
            writer.writerows(self.motion_records)


def main():
    # Forklift 2 parks outside all three expected delivery/return paths.
    traffic = ScriptedTraffic()
    traffic.set_pose('forklift_2', -2.75, 5.5, 0.0)
    traffic.set_pose('forklift_1', 0.0, 1.75, math.pi / 2)
    rclpy.init()
    node = IntegratedBatch()
    success = False
    try:
        print('Waiting for sensors, localization and payload bridge...')
        deadline = time.monotonic() + 20.0
        while rclpy.ok() and (
            node.pose is None or not node.points or node.sim_time is None
            or node.match_count == 0 or node.pub.get_subscription_count() == 0
            or node.attach_pub.get_subscription_count() == 0
            or node.detach_pub.get_subscription_count() == 0
            or node.count_publishers('/payload/state') == 0
        ):
            if time.monotonic() > deadline:
                raise RuntimeError('Initialization timeout')
            rclpy.spin_once(node, timeout_sec=0.1)
        node.stop()
        node.check_sensors()
        if math.dist(node.pose[:2], node.start) > 0.10:
            raise RuntimeError('Restart Gazebo before testing')
        batch_ok = node.execute_batch()
        first = node.job_metrics[0] if node.job_metrics else {}
        success = (batch_ok and len(node.motion_records) == 55
                   and first.get('station') == 'B' and first.get('wait_count') == 2
                   and first.get('replans') == 1 and first.get('recovery_backups') == 1
                   and not node.loaded and node.payload_state == 'detached')
        print(f'[INTEGRATION] Traffic updates: {len(node.motion_records)}')
        print(f'[INTEGRATION] Accepted scans: {node.match_count} | Rejected scans: {node.rejected_matches}')
        print(f'[INTEGRATION] Total batch simulation time: {node.elapsed():.2f} s')
    except (Exception, KeyboardInterrupt) as exc:
        node.stop()
        # Preserve SAFE_HOLD as the last state if the job was safely deferred.
        if node.state.name != 'SAFE_HOLD':
            node.transition(State.FAILED)
        if node.scheduler.active is not None:
            node.scheduler.finish(node.elapsed(), success=False)
        print(f'[INTEGRATION ERROR] {exc}')
    finally:
        if rclpy.ok():
            node.stop()
        node.traffic_executor.shutdown(wait=True)
        node.save_integrated_results()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('INTEGRATED BATCH RESULT:', 'PASS' if success else 'FAIL')
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
