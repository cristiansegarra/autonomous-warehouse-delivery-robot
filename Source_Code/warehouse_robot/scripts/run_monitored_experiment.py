import argparse
import json
import signal
import subprocess
import sys
import time

from pathlib import Path

package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package))

from warehouse_robot.collision_monitor import (
    CollisionMonitor
)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        '--scenario',
        required=True,
        choices=['persistent', 'beyond_goal', 'both_blocked', 'moving_traffic', 'integrated_batch']
    )

    args = parser.parse_args()

    scenarios = {
        'integrated_batch': (
            'test_integrated_batch.py',
            'INTEGRATED BATCH RESULT: PASS'
        ),
        'moving_traffic': (
            'test_moving_traffic.py',
            'MOVING TRAFFIC TEST RESULT: PASS'
        ),
        'persistent': (
            'test_persistent_blockage.py',
            'RECOVERY TEST RESULT: PASS'
        ),
        'beyond_goal': (
            'test_beyond_goal.py',
            'BEYOND-GOAL TEST RESULT: PASS'
        ),
        'both_blocked': (
            'test_both_blocked.py',
            'SAFETY TEST RESULT: PASS'
        )
    }

    script, pass_marker = scenarios[args.scenario]

    results = package / 'results'
    results.mkdir(exist_ok=True)

    prefix = f'monitored_{args.scenario}'

    controller_log = results / f'{prefix}_controller.txt'
    output = results / f'{prefix}_results.json'

    monitor = CollisionMonitor(event_gap=0.10)

    print('\nWaiting for transport discovery...')
    time.sleep(2.0)
    monitor.check_health()

    initial = monitor.summary()

    if initial['collision_events'] != 0:
        raise RuntimeError(
            'Initial environment contains robot contacts'
        )

    start = initial['simulation_time']

    print(f'\n[EXPERIMENT] Scenario: {args.scenario}')
    print(f'[EXPERIMENT] Start time: {start:.3f} s')
    print('[EXPERIMENT] Collision monitoring active')

    process = None
    error = None
    return_code = None

    try:

        with controller_log.open('w') as log:

            process = subprocess.Popen(
                [
                    sys.executable,
                    '-u',
                    str(package / 'scripts' / script)
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                cwd=str(package)
            )

            deadline = time.monotonic() + (
                420.0 if args.scenario == 'integrated_batch'
                else 180.0
            )
            position = 0

            while True:

                monitor.check_health()

                with controller_log.open('r') as reader:

                    reader.seek(position)

                    text = reader.read()

                    position = reader.tell()

                if text:
                    print(text, end='', flush=True)

                return_code = process.poll()

                if return_code is not None:
                    break

                if time.monotonic() > deadline:
                    raise RuntimeError(
                        'Experiment wall-clock timeout'
                    )

                time.sleep(0.10)

        # Allow outstanding contact messages to arrive.
        time.sleep(1.0)

        monitor.check_health()

    except (Exception, KeyboardInterrupt) as exc:

        error = str(exc) or type(exc).__name__

        print(f'[EXPERIMENT ERROR] {error}')

    finally:

        if process is not None and process.poll() is None:

            process.send_signal(signal.SIGINT)

            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

        if process is not None:
            return_code = process.returncode

    summary = monitor.summary()

    log_text = (
        controller_log.read_text()
        if controller_log.exists()
        else ''
    )

    controller_pass = (
        return_code == 0
        and pass_marker in log_text
    )

    monitoring_pass = (
        error is None
        and not summary['monitor_errors']
        and summary['simulation_time'] > start
    )

    collision_free = (
        monitoring_pass
        and summary['collision_events'] == 0
    )

    success = (
        controller_pass
        and monitoring_pass
        and collision_free
    )

    summary.update({
        'scenario': args.scenario,
        'controller_return_code': return_code,
        'controller_pass': controller_pass,
        'monitoring_pass': monitoring_pass,
        'collision_free': collision_free,
        'experiment_error': error,
        'experiment_pass': success
    })

    output.write_text(
        json.dumps(summary, indent=2)
    )

    print('\n' + '=' * 55)
    print('MONITORED EXPERIMENT RESULTS')
    print('=' * 55)

    print(json.dumps(summary, indent=2))

    print(
        '\nCONTROLLER RESULT:',
        'PASS' if controller_pass else 'FAIL'
    )

    print(
        'MONITORING RESULT:',
        'PASS' if monitoring_pass else 'FAIL'
    )

    print(
        'COLLISION-FREE RESULT:',
        'PASS' if collision_free else 'FAIL'
    )

    print(
        'MONITORED EXPERIMENT RESULT:',
        'PASS' if success else 'FAIL'
    )

    print(f'Results saved: {output}')

    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
