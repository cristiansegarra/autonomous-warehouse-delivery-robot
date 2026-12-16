"""Matched clear-aisle and short-blockage trials. Run once per freshly launched world.
Ground truth and contacts are evaluation-only; the controller uses LiDAR/odom.
"""
import argparse
import json
import math
import re
import subprocess
import time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from warehouse_robot.astar_planner import corners

import rclpy

from test_delivery import State
from test_persistent_blockage import RecoveryDelivery, RecoveryState
from warehouse_robot.collision_monitor import CollisionMonitor


class StrategyDelivery(RecoveryDelivery):
    def __init__(self, strategy, scenario):
        super().__init__()
        self.strategy = strategy
        self.matcher.trim_fraction = 0.20
        self.matcher.min_inlier_fraction = 0.75
        self.matcher.inlier_tolerance = 0.12
        self.mission_limit = 90.0
        self.wait_limit = 5.0
        self.scenario = scenario
        self.station_name = 'A' if scenario == 'clear' else 'C'
        self.station = self.planner.layout['locations'][f'station_{self.station_name.lower()}']
        self.backup_required = True
        self.traffic = scenario == 'temporary'
        self.traffic_executor = ThreadPoolExecutor(max_workers=1)
        self.traffic_future = None
        self.forklift_y = 1.75
        self.next_update = 1.0
        self.pending_y = None
        self.clear_command_time = None
        self.traffic_records = []

    def check_sensors(self):
        super().check_sensors()
        if not self.traffic or self.mission_start is None:
            return
        elapsed = self.sim_time - self.mission_start
        if self.traffic_future is not None:
            if not self.traffic_future.done():
                return
            self.traffic_future.result()
            self.traffic_future = None
            self.forklift_y = self.pending_y
            self.traffic_records.append({'command_time_s': self.clear_command_time,
                                         'time_s': elapsed, 'x_m': 0.0, 'y_m': self.forklift_y})
            print(f'[TRAFFIC] Clearance acknowledged | t={elapsed:.3f} s', flush=True)
        if self.clear_command_time is not None or elapsed < self.next_update:
            return
        self.clear_command_time = elapsed
        self.pending_y = 4.5
        print(f'[TRAFFIC] Scheduled clearance command | t={elapsed:.3f} s', flush=True)
        self.traffic_future = self.traffic_executor.submit(clear_forklift)


    def execute_delivery(self):
        self.mission_start = self.sim_time
        self.transition(State.IDLE)
        pickup_path = self.planner.plan(self.start, self.pickup)
        preferred = self.make_route()
        if not pickup_path or not preferred:
            raise RuntimeError('Initial route unavailable')
        self.original_distance = self.planner.length(pickup_path) + self.loaded_planner.length(preferred)
        self.planned_distance = self.original_distance
        route = corners(preferred)
        print(f'[MISSION] Station {self.station_name} | Preferred route: {route}')
        # Short pickup blockage should clear before the five-second threshold.
        # Both strategies use the exact same observation and waiting routine.
        clear, _ = self.wait_for_clearance(self.pickup)
        if not clear:
            raise RuntimeError('Temporary pickup blockage exceeded threshold; stopped outside aisle')
        self.transition(State.NAVIGATE_TO_PICKUP)
        self.check_turn_clearance()
        for waypoint in corners(pickup_path)[1:]:
            self.navigate(waypoint)
        self.pickup_error = self.verify_goal(self.pickup)
        self.transition(State.LOAD)
        self.loading_time = self.stationary_wait(2.0, self.pickup)
        self.loaded = True
        self.verify_goal(self.pickup)
        if route[1] != self.south:
            raise RuntimeError('Unexpected delivery exit')
        clear, _ = self.wait_for_clearance(self.south)
        if not clear:
            raise RuntimeError('Unexpected south exit blockage')
        self.transition(State.BACKUP)
        self.reverse_to(self.south)
        self.backup_error = self.verify_goal(self.south)
        self.stop()
        self.follow_route(route[2:])
        self.delivery_error = self.verify_goal(self.station)
        self.transition(State.UNLOAD)
        self.unloading_time = self.stationary_wait(2.0, self.station)
        self.loaded = False
        if self.payload_state != 'detached':
            raise RuntimeError('Physical unloading not confirmed')
        self.transition(State.COMPLETE)
        self.stop()
        self.print_results()

    def wait_for_clearance(self, goal):
        # Both strategies use the same scan confirmation and stationary checks.
        # Only the proposed strategy may leave WAIT after five seconds to replan.
        self.stop()
        self.check_sensors()
        result = self.inspect_route(goal)
        if not result['blocked']:
            return True, result
        self.wait_count += 1
        self.transition(RecoveryState.WAIT)
        started = self.sim_time
        initial = self.pose[:2]
        previous_scan = self.last_scan
        clear_scans = 0
        last_print = -5.0
        wall_deadline = time.monotonic() + 180.0
        try:
            while rclpy.ok():
                self.command()
                rclpy.spin_once(self, timeout_sec=0.05)
                self.check_sensors()  # Includes the identical 90 s mission limit.
                elapsed = self.sim_time - started
                displacement = math.dist(self.pose[:2], initial)
                self.wait_max_displacement = max(self.wait_max_displacement, displacement)
                if displacement > 0.10:
                    raise RuntimeError('Robot displaced during WAIT')
                if time.monotonic() > wall_deadline:
                    raise RuntimeError('WAIT wall-clock timeout')
                if self.last_scan != previous_scan:
                    previous_scan = self.last_scan
                    result = self.inspect_route(goal)
                    clear_scans = 0 if result['blocked'] else clear_scans + 1
                if elapsed - last_print >= 5.0:
                    print(f'[WAIT] {elapsed:.2f} s | Blocked: {result["blocked"]} | Clear scans: {clear_scans}/3')
                    last_print = elapsed
                if clear_scans >= 3:
                    print('[WAIT] Route clearance confirmed')
                    return True, result
                if self.strategy == 'proposed' and elapsed >= self.wait_limit:
                    if result['blocked']:
                        print('[WAIT] Persistent blockage confirmed')
                        return False, result
                    # If clearance is uncertain, remain stopped until confirmed.
            raise RuntimeError('WAIT interrupted')
        finally:
            self.wait_duration += self.sim_time - started
            self.stop()


def clear_forklift():
    # Controlled instantaneous relocation, not a continuous motion trajectory.
    # subprocess.run waits outside the ROS executor and releases the Python GIL.
    request = ('name: "forklift_1" position { x: 0 y: 4.5 z: 0 } '
               'orientation { z: 0.7071067811865475 w: 0.7071067811865476 }')
    reply = subprocess.run(['gz', 'service', '-s', '/world/warehouse/set_pose',
                            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '3000', '--req', request],
                           capture_output=True, text=True, timeout=6)
    if reply.returncode != 0 or not re.search(r'data:\s*true', reply.stdout):
        raise RuntimeError('Traffic clearance command failed: ' + reply.stdout + reply.stderr)
    return True


def ground_truth(name='delivery_robot'):
    text = subprocess.check_output(['gz', 'model', '-m', name, '--pose'], text=True, timeout=10)
    match = re.search(r'\[\s*([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s*\]\s*\[\s*([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s*\]', text)
    if match is None:
        raise RuntimeError(f'Could not parse Gazebo pose for {name}')
    return [float(x) for x in match.groups()], text


def place_forklift(name, x, y, yaw, out):
    # Setup only; the navigation controller never uses ground truth.
    request = (f'name: "{name}" position {{ x: {x} y: {y} z: 0 }} '
               f'orientation {{ z: {math.sin(yaw / 2):.16g} '
               f'w: {math.cos(yaw / 2):.16g} }}')
    command = ['gz', 'service', '-s', '/world/warehouse/set_pose',
               '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
               '--timeout', '3000', '--req', request]
    for attempt in range(1, 4):
        try:
            reply = subprocess.run(command, capture_output=True, text=True, timeout=8)
            print(f'[SETUP] {name} attempt {attempt}: {reply.stdout.strip()} {reply.stderr.strip()}', flush=True)
            if reply.returncode != 0 or not re.search(r'data:\s*true', reply.stdout):
                raise RuntimeError('set_pose did not confirm success')
            time.sleep(0.3)
            pose, raw = ground_truth(name)
            (out / f'{name}_initial_pose.txt').write_text(raw)
            yaw_error = abs(math.atan2(math.sin(pose[5]-yaw), math.cos(pose[5]-yaw)))
            if math.dist(pose[:3], (x, y, 0.0)) > 0.03 or yaw_error > 0.03:
                raise RuntimeError(f'Pose readback mismatch: {pose}')
            print(f'[SETUP] Verified {name}: ({pose[0]:.3f}, {pose[1]:.3f}), yaw={pose[5]:.3f}', flush=True)
            return
        except (RuntimeError, subprocess.SubprocessError) as exc:
            print(f'[SETUP] {name} attempt {attempt} failed: {exc}', flush=True)
            if attempt < 3:
                time.sleep(1.0)
    raise RuntimeError(f'Traffic setup failed after 3 attempts: {name}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', choices=['clear', 'temporary'], required=True)
    parser.add_argument('--strategy', choices=['baseline', 'proposed'], required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if (out / 'trial.json').exists():
        raise RuntimeError('Refusing to overwrite a completed trial directory')

    # Preflight only: prevent accidental runs from a previous delivery pose.
    initial_pose, initial_text = ground_truth()
    (out / 'initial_pose.txt').write_text(initial_text)
    if math.hypot(*initial_pose[:2]) > 0.10 or abs(initial_pose[5]) > 0.10:
        raise RuntimeError('Fresh Gazebo world required; restart before every trial')

    monitor = CollisionMonitor(event_gap=0.10)
    time.sleep(2.0)
    monitor.check_health()
    monitor_start = monitor.summary()['simulation_time']
    if monitor.summary()['collision_events']:
        raise RuntimeError('Initial robot contact detected')
    # Identical setup for both strategies; no scheduled clearance in this case.
    try:
        place_forklift('forklift_2', -2.75, 5.5, 0.0, out)
        if args.scenario == 'clear':
            place_forklift('forklift_1', 2.75, 5.5, 0.0, out)
        else:
            place_forklift('forklift_1', 0.0, 1.75, math.pi / 2, out)
        monitor.check_health()
        pose_after_setup, raw_after_setup = ground_truth()
        (out / 'robot_pose_after_setup.txt').write_text(raw_after_setup)
        if math.hypot(*pose_after_setup[:2]) > 0.10 or abs(pose_after_setup[5]) > 0.10:
            raise RuntimeError('Robot moved during setup; restart Gazebo')
        if monitor.summary()['collision_events']:
            raise RuntimeError('Robot contact during traffic setup')
    except Exception as exc:
        print(f'[SETUP ERROR] {exc}', flush=True)
        (out / 'setup_error.json').write_text(json.dumps({
            'strategy': args.strategy, 'scenario': args.scenario,
            'outcome': 'setup_error', 'error': str(exc), 'formal_trial_started': False,
            'contact_monitor': monitor.summary()}, indent=2))
        return 1
    (out / 'traffic_setup.txt').write_text('forklift_2: (-2.75, 5.5, 0) stationary\n' + ('forklift_1: (2.75, 5.5, 0) stationary\n' if args.scenario == 'clear' else 'forklift_1: (0, 1.75, pi/2), scheduled discrete relocation to (0, 4.5, pi/2) at mission t=1.0 s; same for both strategies\n'))
    print(f'[TRIAL] {args.scenario} | {args.strategy} | limit 90 s')
    rclpy.init()
    node = StrategyDelivery(args.strategy, args.scenario)
    error = None
    outcome = 'controller_error'
    final_pose = None
    final_forklift_pose = None
    evaluation_error = None
    try:
        deadline = time.monotonic() + 20.0
        while rclpy.ok() and (node.pose is None or not node.points or node.sim_time is None
            or node.match_count == 0 or node.pub.get_subscription_count() == 0
            or node.attach_pub.get_subscription_count() == 0 or node.detach_pub.get_subscription_count() == 0
            or node.count_publishers('/payload/state') == 0):
            if time.monotonic() > deadline:
                raise RuntimeError('Initialization timeout')
            rclpy.spin_once(node, timeout_sec=0.1)
        node.stop()
        node.check_sensors()
        if math.dist(node.pose[:2], node.start) > 0.10:
            raise RuntimeError('Initial localization outside start tolerance')
        node.execute_delivery()
        if node.state == State.COMPLETE and not node.loaded and node.payload_state == 'detached':
            outcome = 'completed'
        else:
            raise RuntimeError('Delivery completion not confirmed')
    except (Exception, KeyboardInterrupt) as exc:
        error = str(exc) or type(exc).__name__
        if error == 'Mission time limit exceeded':
            outcome = 'mission_timeout'
        node.stop()
        node.transition(State.FAILED)
        print(f'[TRIAL STOP] {error}')
    finally:
        node.stop()
        node.traffic_executor.shutdown(wait=True)
        try:
            time.sleep(1.0)
            monitor.check_health()
            final_pose, final_text = ground_truth()
            (out / 'final_pose.txt').write_text(final_text)
            if args.scenario == 'temporary':
                final_forklift_pose, final_forklift_text = ground_truth('forklift_1')
                (out / 'forklift_1_final_pose.txt').write_text(final_forklift_text)
        except Exception as exc:
            evaluation_error = str(exc)
        summary = monitor.summary()
        elapsed = None if node.mission_start is None else node.sim_time - node.mission_start
        actual_error = None if final_pose is None else math.dist(final_pose[:2], node.station)
        monitoring_ok = (evaluation_error is None and not summary['monitor_errors']
                         and summary['simulation_time'] > monitor_start)
        success = (outcome == 'completed' and elapsed is not None and elapsed < 90.0
                   and actual_error is not None and actual_error <= 0.25
                   and node.pickup_error is not None and node.pickup_error <= 0.25
                   and monitoring_ok and summary['collision_events'] == 0)
        scenario_valid = (node.wait_count == 0 if args.scenario == 'clear' else
                          node.wait_count == 1 and 0 < node.wait_duration < 5.0
                          and len(node.traffic_records) == 1 and node.forklift_y >= 4.5
                          and final_forklift_pose is not None
                          and math.dist(final_forklift_pose[:3], (0.0, 4.5, 0.0)) <= 0.03
                          and abs(final_forklift_pose[5] - math.pi/2) <= 0.03)
        result = {
            'scenario': args.scenario, 'strategy': args.strategy, 'station': node.station_name,
            'mission_limit_s': 90.0, 'initial_wait_threshold_s': 5.0,
            'outcome': outcome, 'delivery_success': success, 'scenario_valid': scenario_valid, 'controller_error': error,
            'evaluation_error': evaluation_error, 'monitoring_pass': monitoring_ok,
            'mission_sim_s': elapsed, 'wait_s': node.wait_duration, 'wait_count': node.wait_count,
            'max_estimated_wait_displacement_m': node.wait_max_displacement,
            'recovery_backups': node.recovery_backups, 'replans': node.replan_count,
            'original_planned_m': node.original_distance, 'revised_planned_m': node.planned_distance,
            'estimated_pickup_error_m': node.pickup_error, 'estimated_delivery_error_m': node.delivery_error,
            'actual_final_distance_to_station_m': actual_error,
            'final_ground_truth_xyz_rpy': final_pose, 'final_corrected_pose': node.pose,
            'final_state': node.state.name, 'loaded': node.loaded, 'payload_state': node.payload_state,
            'accepted_scans': node.match_count, 'rejected_scans': node.rejected_matches,
            'contact_monitor': summary,
            'traffic_updates': len(node.traffic_records),
            'traffic_protocol': 'stationary' if args.scenario == 'clear' else 'single_scheduled_relocation_t1s',
            'final_forklift_1_ground_truth_xyz_rpy': final_forklift_pose,
            'traffic_records': node.traffic_records,
            'aisle_rule_independent_audit': 'not yet performed',
        }
        (out / 'trial.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        print('\nMATCHED STRATEGY TRIAL RESULTS\n' + json.dumps(result, indent=2))
        print('DELIVERY SUCCESS:', success)
        print('TRIAL OUTCOME:', outcome)
        print('Results saved:', out)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    # A valid mission timeout is an experimental outcome, not a runner error.
    return 0 if monitoring_ok and scenario_valid and outcome in ('completed', 'mission_timeout') else 1


if __name__ == '__main__':
    raise SystemExit(main())
