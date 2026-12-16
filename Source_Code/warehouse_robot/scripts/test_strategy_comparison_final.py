"""Matched late-detour and both-approaches-blocked trials. Run once per freshly launched world.
Ground truth and contacts are evaluation-only; the controller uses LiDAR/odom.
"""
import argparse
import json
import math
import re
import subprocess
import time
from pathlib import Path

import rclpy
from concurrent.futures import ThreadPoolExecutor
from warehouse_robot.astar_planner import corners

from test_delivery import State
from test_persistent_blockage import RecoveryDelivery, RecoveryState
from warehouse_robot.collision_monitor import CollisionMonitor


# All traffic events are fixed in mission simulation time, independent of strategy.
# Coordinates are used by scripted traffic only, never for clearance decisions.
PARK = (-2.75, 5.5, 0.0)
SCHEDULES = {
    'both_blocked': [
        (15.0, 'forklift_2', 0.0, 0.0, 0.0),
        (27.0, 'forklift_2', *PARK),
        (40.0, 'forklift_1', -2.75, 0.0, 0.0),
    ],
    'detour': [
        (24.0, 'forklift_2', 2.75, 3.5, math.pi / 2),
        (54.0, 'forklift_2', *PARK),
    ],
}


def move_traffic(name, x, y, yaw):
    request = (f'name: "{name}" position {{ x: {x} y: {y} z: 0 }} '
               f'orientation {{ z: {math.sin(yaw/2):.16g} w: {math.cos(yaw/2):.16g} }}')
    reply = subprocess.run(['gz', 'service', '-s', '/world/warehouse/set_pose',
                            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '3000', '--req', request],
                           capture_output=True, text=True, timeout=6)
    if reply.returncode != 0 or not re.search(r'data:\s*true', reply.stdout):
        raise RuntimeError('Scheduled traffic event failed: ' + reply.stdout + reply.stderr)


class StrategyDelivery(RecoveryDelivery):
    def __init__(self, strategy, scenario):
        super().__init__()
        self.strategy = strategy
        self.scenario = scenario
        self.matcher.trim_fraction = 0.20
        self.matcher.min_inlier_fraction = 0.75
        self.matcher.inlier_tolerance = 0.12
        self.mission_limit = 90.0
        self.wait_limit = 5.0
        self.traffic_executor = ThreadPoolExecutor(max_workers=1)
        self.traffic_future = None
        self.traffic_index = 0
        self.traffic_records = []
        self.traffic_pending = None
        self.both_blocked_observed = False
        self.no_route_checks = 0
        self.safe_hold_s = 0.0
        self.detour_observed = False
        self.detour_wait_s = 0.0

    def check_sensors(self):
        super().check_sensors()
        if self.mission_start is None:
            return
        elapsed = self.sim_time - self.mission_start
        if self.traffic_future is not None:
            if not self.traffic_future.done():
                return
            self.traffic_future.result()
            self.traffic_records.append(dict(self.traffic_pending, acknowledged_s=elapsed))
            print(f'[TRAFFIC] Acknowledged event {self.traffic_index} at {elapsed:.3f} s', flush=True)
            self.traffic_future = None
        events = SCHEDULES[self.scenario]
        if self.traffic_index >= len(events):
            return
        when, name, x, y, yaw = events[self.traffic_index]
        if elapsed < when:
            return
        # Safety check only: a scheduled event must never relocate onto the robot.
        if math.dist(self.pose[:2], (x, y)) < 1.0:
            raise RuntimeError('Unsafe scripted traffic event proximity')
        self.traffic_pending = dict(scheduled_s=when, command_s=elapsed, model=name,
                                    x_m=x, y_m=y, yaw_rad=yaw)
        self.traffic_index += 1
        print(f'[TRAFFIC] Event {self.traffic_index}: {name} -> ({x}, {y}) at {elapsed:.3f} s', flush=True)
        self.traffic_future = self.traffic_executor.submit(move_traffic, name, x, y, yaw)

    def east_blocked(self, goal):
        # Called while stationary at the south cross aisle. Inspect the east lane
        # with the same half-width, goal margin and 3-point rule as central LiDAR.
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        remaining = goal[1] - y
        distances = []
        for px, py in self.points:
            wx, wy = x+c*px-s*py, y+s*px+c*py
            ahead = wy-y
            if abs(wx-goal[0]) <= self.detector.half_width and 0 <= wy <= 5.5 and 0 < ahead <= remaining+self.detector.goal_margin:
                distances.append(ahead)
        return {'blocked': len(distances) >= 3, 'nearest': min(distances, default=math.inf)}

    def wait_for_clearance(self, goal):
        return self.observe_clearance(goal, east=False)

    def observe_clearance(self, goal, east=False):
        self.stop()
        self.check_sensors()
        inspect = self.east_blocked if east else self.inspect_route
        result = inspect(goal)
        if not result['blocked']:
            return True, result
        self.wait_count += 1
        self.transition(RecoveryState.WAIT)
        started = self.sim_time
        initial = self.pose[:2]
        previous_scan = self.last_scan
        clear_scans = south_clear_scans = 0
        last_print = -5.0
        hold_start = None
        wall_deadline = time.monotonic() + 180.0
        if east:
            self.detour_observed = True
            print('[DETOUR] New obstruction in east lane; waiting at cross aisle')
        try:
            while rclpy.ok():
                self.command()
                rclpy.spin_once(self, timeout_sec=0.05)
                self.check_sensors()
                elapsed = self.sim_time - started
                displacement = math.dist(self.pose[:2], initial)
                self.wait_max_displacement = max(self.wait_max_displacement, displacement)
                if displacement > 0.10:
                    raise RuntimeError('Robot displaced during WAIT')
                if time.monotonic() > wall_deadline:
                    raise RuntimeError('WAIT wall-clock timeout')
                if self.last_scan != previous_scan:
                    previous_scan = self.last_scan
                    result = inspect(goal)
                    clear_scans = 0 if result['blocked'] else clear_scans + 1
                    if not east:
                        south = self.inspect_route(self.south)
                        south_clear_scans = 0 if south['blocked'] else south_clear_scans+1
                        if result['blocked'] and south['blocked']:
                            self.both_blocked_observed = True
                        if self.strategy == 'proposed' and elapsed >= self.wait_limit and result['blocked']:
                            if south['blocked'] and hold_start is None:
                                self.update_blocked_segments(result)
                                if self.safe_planner.plan(self.pose[:2], self.station, blocked_segments=self.blocked_segments):
                                    raise RuntimeError('Planner returned path despite blocked entrances')
                                self.no_route_checks += 1
                                hold_start = self.sim_time
                                print('[SAFE_HOLD] No safe exit; maintaining zero velocity')
                if elapsed-last_print >= 5.0:
                    print(f'[WAIT] {elapsed:.2f} s | Blocked: {result["blocked"]} | Clear scans: {clear_scans}/3')
                    last_print = elapsed
                if clear_scans >= 3:
                    print('[WAIT] Route clearance confirmed')
                    return True, result
                # At the pickup only: allow recovery after three clear rear scans.
                # At the east cross aisle, hold until clearance, not an unsafe turn.
                if not east and self.strategy == 'proposed' and elapsed >= self.wait_limit and result['blocked'] and south_clear_scans >= 3:
                    print('[RECOVERY] South exit confirmed clear; checking alternative')
                    return False, result
            raise RuntimeError('WAIT interrupted')
        finally:
            duration = self.sim_time-started
            self.wait_duration += duration
            if hold_start is not None:
                self.safe_hold_s += self.sim_time-hold_start
            if east:
                self.detour_wait_s += duration
            self.stop()

    def follow_route(self, waypoints, aligned_first=False):
        # The original recovery route is unchanged; add a LiDAR inspection before
        # entering the east lane after a detour. No traffic schedule is consulted.
        self.transition(State.NAVIGATE_TO_STATION)
        for index, waypoint in enumerate(waypoints):
            if (math.dist(waypoint, self.station) < 0.01 and
                    math.dist(self.pose[:2], (2.75, 0.0)) < 0.25):
                self.observe_clearance(waypoint, east=True)
                self.transition(State.NAVIGATE_TO_STATION)
            super().follow_route([waypoint], aligned_first=(index == 0 and aligned_first))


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
    parser.add_argument('--scenario', choices=['both_blocked', 'detour'], required=True)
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
        place_forklift('forklift_1', 0.0, 4.5, math.pi / 2, out)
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
    (out / 'traffic_setup.txt').write_text('forklift_1: (0, 4.5, pi/2)\nforklift_2: (-2.75, 5.5, 0)\n' + json.dumps(SCHEDULES[args.scenario], indent=2))
    print(f'[TRIAL] {args.scenario} | {args.strategy} | station B | limit 90 s')
    rclpy.init()
    node = StrategyDelivery(args.strategy, args.scenario)
    error = None
    outcome = 'controller_error'
    final_pose = None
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
        final_traffic = {}
        try:
            time.sleep(1.0)
            monitor.check_health()
            final_pose, final_text = ground_truth()
            (out / 'final_pose.txt').write_text(final_text)
            for name in ('forklift_1', 'forklift_2'):
                pose, raw = ground_truth(name)
                final_traffic[name] = pose
                (out / f'{name}_final_pose.txt').write_text(raw)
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
        expected_final = {'forklift_1': (0.0, 4.5, math.pi/2), 'forklift_2': PARK}
        for _, name, x, y, yaw in SCHEDULES[args.scenario]:
            expected_final[name] = (x,y,yaw)
        traffic_valid = (len(node.traffic_records) == len(SCHEDULES[args.scenario]) and
                         all(0 <= r['command_s']-r['scheduled_s'] <= 0.5 and r['acknowledged_s']-r['command_s'] <= 2.0 for r in node.traffic_records) and
                         all(name in final_traffic and math.dist(final_traffic[name][:3], (x,y,0.0)) <= 0.03 and abs(math.atan2(math.sin(final_traffic[name][5]-yaw),math.cos(final_traffic[name][5]-yaw))) <= 0.03 for name,(x,y,yaw) in expected_final.items()))
        scenario_valid = traffic_valid and (node.both_blocked_observed if args.scenario == 'both_blocked' else True)
        if args.strategy == 'proposed':
            scenario_valid = scenario_valid and (node.no_route_checks >= 1 and node.safe_hold_s > 0 if args.scenario == 'both_blocked' else node.detour_observed and node.detour_wait_s > 0)
        result = {
            'scenario': args.scenario, 'strategy': args.strategy, 'station': 'B',
            'mission_limit_s': 90.0, 'initial_wait_threshold_s': 5.0,
            'outcome': outcome, 'delivery_success': success, 'controller_error': error,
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
            'scenario_valid': scenario_valid, 'traffic_valid': traffic_valid,
            'traffic_records': node.traffic_records, 'final_traffic_poses': final_traffic,
            'both_blocked_observed': node.both_blocked_observed, 'no_route_checks': node.no_route_checks,
            'safe_hold_s': node.safe_hold_s, 'detour_observed': node.detour_observed,
            'detour_wait_s': node.detour_wait_s,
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
    return 0 if monitoring_ok and scenario_valid and (success or outcome == 'mission_timeout') and summary['collision_events'] == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
