import math
import sys

from pathlib import Path

package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package))

from warehouse_robot.safe_route_planner import (
    SafeRoutePlanner
)

from warehouse_robot.astar_planner import corners


planner = SafeRoutePlanner(
    package / 'config/warehouse_layout.json',
    clearance=0.40
)

pickup = (0.0, 2.75)
station = (2.75, 5.50)

tests = [
    (
        'Clear preferred route',
        (),
        [
            (0.0, 2.75),
            (0.0, 5.50),
            (2.75, 5.50)
        ],
        5.50
    ),
    (
        'Persistent north blockage',
        ((4.05, 4.95),),
        [
            (0.0, 2.75),
            (0.0, 0.0),
            (2.75, 0.0),
            (2.75, 5.50)
        ],
        11.00
    ),
    (
        'Both entrances blocked',
        (
            (4.05, 4.95),
            (1.25, 2.00)
        ),
        [],
        0.0
    ),
    (
        'Preferred route restored',
        (),
        [
            (0.0, 2.75),
            (0.0, 5.50),
            (2.75, 5.50)
        ],
        5.50
    )
]

passed = 0

for name, segments, expected, distance in tests:

    print('\n' + '=' * 55)
    print(name)
    print('=' * 55)

    path = planner.plan(
        pickup,
        station,
        blocked_segments=segments
    )

    waypoints = corners(path)
    length = planner.length(path)

    print('Blocked segments:', segments)

    if path:

        print('Route found')
        print(f'Loaded travel distance: {length:.2f} m')

        for waypoint in waypoints:

            print('Waypoint:', waypoint)

    else:

        print('No valid route available')

    success = (
        waypoints == expected
        and math.isclose(length, distance)
    )

    passed += int(success)

    print(
        'RESULT:',
        'PASS' if success else 'FAIL'
    )

print('\n' + '=' * 55)
print(f'Replanning tests passed: {passed}/{len(tests)}')
print('=' * 55)

sys.exit(0 if passed == len(tests) else 1)
