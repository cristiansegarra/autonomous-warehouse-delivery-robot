import json
import re
import subprocess
import sys
import time

from pathlib import Path

package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package))

from warehouse_robot.collision_monitor import (
    CollisionMonitor
)


def move_forklift(x, y):

    request = (
        f'name: "forklift_2" '
        f'position {{ x: {x} y: {y} z: 0 }} '
        'orientation { w: 1 }'
    )

    result = subprocess.run(
        [
            'gz', 'service',
            '-s', '/world/warehouse/set_pose',
            '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000',
            '--req', request
        ],
        capture_output=True,
        text=True,
        timeout=6
    )

    if (
        result.returncode != 0
        or not re.search(
            r'data:\s*true',
            result.stdout
        )
    ):

        raise RuntimeError(
            'Forklift relocation failed: '
            + result.stdout
            + result.stderr
        )

    print(
        f'[TRAFFIC] Forklift moved to ({x}, {y})'
    )


def observe(monitor, duration):

    deadline = time.monotonic() + duration

    while time.monotonic() < deadline:

        monitor.check_health()

        time.sleep(0.10)


def main():

    monitor = CollisionMonitor(
        event_gap=0.10
    )

    print('\nWaiting for transport discovery...')

    time.sleep(2.0)

    monitor.check_health()

    start_time = monitor.summary()[
        'simulation_time'
    ]

    print('\nTEST 1: No-contact baseline')

    observe(monitor, 5.0)

    baseline = monitor.summary()

    baseline_pass = (
        baseline['collision_events'] == 0
        and baseline['simulation_time'] > start_time
        and not baseline['monitor_errors']
    )

    print(
        'Baseline collision events:',
        baseline['collision_events']
    )

    print(
        'BASELINE RESULT:',
        'PASS' if baseline_pass else 'FAIL'
    )

    if not baseline_pass:

        return 1

    print('\nTEST 2: Controlled forklift collision')

    try:

        move_forklift(0.55, 0.0)

        observe(monitor, 3.0)

    finally:

        move_forklift(-2.75, 0.0)

    print('\nTEST 3: Collision event grouping')

    observe(monitor, 2.0)

    summary = monitor.summary()

    events = summary['events']

    grouping_pass = (
        len(events) == 1
        and events[0]['obstacle'] == 'forklift_2'
        and events[0]['records'] > 1
        and events[0]['duration'] > 0.0
        and events[0]['max_depth'] > 0.0
        and not summary['monitor_errors']
    )

    print('\n' + '=' * 55)
    print('COLLISION MONITOR VALIDATION RESULTS')
    print('=' * 55)

    print(json.dumps(summary, indent=2))

    print(
        '\nBASELINE RESULT:',
        'PASS' if baseline_pass else 'FAIL'
    )

    print(
        'EVENT GROUPING RESULT:',
        'PASS' if grouping_pass else 'FAIL'
    )

    success = baseline_pass and grouping_pass

    print(
        'MONITOR TEST RESULT:',
        'PASS' if success else 'FAIL'
    )

    output = (
        package
        / 'results/collision_monitor_results.json'
    )

    output.write_text(
        json.dumps(summary, indent=2)
    )

    print(f'Results saved: {output}')

    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
