"""Sequential fresh-world runs; start with no warehouse simulation running."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

PACKAGE = Path(__file__).resolve().parents[1]


def service_available():
    result = subprocess.run(['gz', 'service', '-l'], capture_output=True,
                            text=True, timeout=10, check=True)
    return '/world/warehouse/set_pose' in result.stdout.splitlines()


def stop_world(process):
    # Signal only the launch process group created by this runner.
    for sig, seconds in [(signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 5)]:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            continue
        # The launch parent may exit before descendants. Wait for service removal.
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if not service_available():
                return
            time.sleep(0.5)
    if service_available():
        raise RuntimeError('Previous Gazebo world still available; stop it manually')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--only', choices=['both_blocked', 'detour', 'both'], default='both')
    args = parser.parse_args()
    root = args.out.resolve()
    root.mkdir(parents=True, exist_ok=True)
    if service_available():
        raise RuntimeError('Close the existing Gazebo launch before starting this runner')
    scenarios = ['both_blocked', 'detour'] if args.only == 'both' else [args.only]
    for scenario in scenarios:
        for strategy in ['baseline', 'proposed']:
            out = root / f'{scenario}_{strategy}'
            out.mkdir(exist_ok=False)
            print(f'\n=== {scenario} / {strategy} ===', flush=True)
            env = dict(os.environ, LIBGL_ALWAYS_SOFTWARE='1')
            with (out / 'gazebo_launch.txt').open('w') as launch_log:
                world = subprocess.Popen(['ros2', 'launch', 'warehouse_robot',
                    'warehouse_monitored.launch.py'], env=env, cwd=PACKAGE,
                    stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    deadline = time.monotonic() + 60
                    while True:
                        if world.poll() is not None:
                            raise RuntimeError('Gazebo launch exited; inspect gazebo_launch.txt')
                        if service_available():
                            topics = subprocess.check_output(['gz', 'topic', '-l'], text=True, timeout=10)
                            if all(f'/evaluation/contacts/{n}' in topics.splitlines() for n in
                                   ['north_wall','south_wall','east_wall','west_wall','rack_1','rack_2','forklift_1','forklift_2']):
                                break
                        if time.monotonic() >= deadline:
                            raise RuntimeError('Gazebo initialization timeout')
                        time.sleep(1)
                    time.sleep(3)
                    with (out / 'experiment_log.txt').open('w') as log:
                        trial = subprocess.Popen([sys.executable, '-u', str(PACKAGE / 'scripts/test_strategy_comparison_final.py'), '--scenario', scenario, '--strategy', strategy, '--out', str(out)], cwd=PACKAGE, stdout=log, stderr=subprocess.STDOUT)
                        try:
                            code = trial.wait(timeout=240)
                        except (KeyboardInterrupt, subprocess.TimeoutExpired):
                            trial.send_signal(signal.SIGINT)
                            try:
                                trial.wait(timeout=10)
                            except subprocess.TimeoutExpired:
                                trial.kill(); trial.wait()
                            raise
                    path = out / 'trial.json'
                    if not path.exists():
                        raise RuntimeError(f'Trial produced no JSON; see {out}')
                    data = json.loads(path.read_text())
                    print(f'Outcome: {data["outcome"]} | Delivery: {data["delivery_success"]} | Time: {data["mission_sim_s"]:.3f} s | Wait: {data["wait_s"]:.3f} s | Collisions: {data["contact_monitor"]["collision_events"]} | Scenario valid: {data["scenario_valid"]}', flush=True)
                    if code != 0 or not data['scenario_valid'] or not data['monitoring_pass'] or data['contact_monitor']['collision_events'] or data['outcome'] not in ('completed', 'mission_timeout') or (data['outcome'] == 'completed' and not data['delivery_success']):
                        raise RuntimeError(f'Trial needs review; stopping remaining runs: {out}')
                finally:
                    stop_world(world)
    print(f'All requested pairs finished. Results: {root}', flush=True)


if __name__ == '__main__':
    main()
