from pathlib import Path
import sys

package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package))

from warehouse_robot.astar_planner import (
    AStarPlanner,
    corners
)

config = package / 'config/warehouse_layout.json'

planner = AStarPlanner(
    config,
    clearance=0.32
)

loaded = AStarPlanner(
    config,
    clearance=0.40
)

locations = planner.layout['locations']

tests = [
    (
        'Clear route to pickup',
        planner,
        'start',
        'pickup',
        ()
    ),
    (
        'South approach blocked',
        planner,
        'start',
        'pickup',
        ((1.75, 2.0),)
    ),
    (
        'Both approaches blocked',
        planner,
        'start',
        'pickup',
        ((1.75, 2.0), (3.5, 3.75))
    ),
    (
        'Loaded route to A',
        loaded,
        'pickup',
        'station_a',
        ()
    ),
    (
        'Loaded route to B',
        loaded,
        'pickup',
        'station_b',
        ()
    ),
    (
        'Loaded route to C',
        loaded,
        'pickup',
        'station_c',
        ()
    ),
]

passed = 0

for name, p, start, goal, blocked in tests:

    print('\n' + '=' * 50)
    print(name)
    print('=' * 50)

    path = p.plan(
        locations[start],
        locations[goal],
        blocked
    )

    if path:
        print('Route found')
        print(f'Path length: {p.length(path):.2f} m')
        print(f'Grid points: {len(path)}')
        print('Waypoints:')

        for x, y in corners(path):
            print(f'  ({x:.2f}, {y:.2f})')

    else:
        print('No valid route available')

    if name == 'Both approaches blocked':
        success = not path

    else:
        success = bool(path) and all(
            p.is_free(p.world_to_grid(v), blocked)
            for v in path
        )

        if name == 'South approach blocked' and path:
            success = (
                success
                and max(v[1] for v in path) >= 4.75
            )

    if success:
        passed += 1
        print('RESULT: PASS')
    else:
        print('RESULT: FAIL')

print('\n' + '=' * 50)
print(f'Tests passed: {passed}/{len(tests)}')
print('=' * 50)
