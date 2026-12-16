import sys
from pathlib import Path

package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package))

from warehouse_robot.job_scheduler import (
    DeliveryJob,
    JobScheduler
)


def job(job_id, station, priority, distance,
        arrival=0.0):

    return DeliveryJob(
        job_id,
        station,
        priority,
        distance,
        arrival
    )


def test_priority():

    s = JobScheduler()

    s.submit(job('J01', 'A', 3, 11.0))
    s.submit(job('J02', 'B', 2, 8.25))
    s.submit(job('J03', 'C', 1, 8.25))

    order = []

    for i in range(3):

        active = s.dispatch(i * 50.0)

        order.append(active.job_id)

        s.finish(i * 50.0 + 40.0)

    print('Execution order:', order)

    assert order == ['J03', 'J02', 'J01']


def test_distance():

    s = JobScheduler()

    s.submit(job('J01', 'A', 3, 11.0))
    s.submit(job('J02', 'B', 3, 8.25))

    active = s.dispatch(0.0)

    print('Selected:', active.job_id)

    assert active.job_id == 'J02'


def test_fifo():

    s = JobScheduler()

    s.submit(job('J01', 'B', 3, 8.25, 0.0))
    s.submit(job('J02', 'C', 3, 8.25, 1.0))

    active = s.dispatch(2.0)

    print('Selected:', active.job_id)

    assert active.job_id == 'J01'


def test_nonpreemptive():

    s = JobScheduler()

    s.submit(job('J01', 'A', 3, 11.0))

    active = s.dispatch(0.0)

    assert active.job_id == 'J01'

    # An urgent request arrives during delivery.
    s.submit(job('J02', 'C', 1, 8.25, 10.0))

    active = s.dispatch(10.0)

    print('During active delivery:', active.job_id)

    assert active.job_id == 'J01'

    s.finish(50.0)

    active = s.dispatch(50.0)

    print('After active delivery:', active.job_id)

    assert active.job_id == 'J02'


def test_future_arrival():

    s = JobScheduler()

    s.submit(job('J01', 'A', 1, 11.0, 30.0))
    s.submit(job('J02', 'B', 3, 8.25, 0.0))

    active = s.dispatch(0.0)

    print('Available job:', active.job_id)

    assert active.job_id == 'J02'

    s.finish(20.0)

    assert s.dispatch(20.0) is None

    active = s.dispatch(30.0)

    assert active.job_id == 'J01'


def test_metrics():

    s = JobScheduler()

    s.submit(job('J01', 'A', 3, 11.0, 5.0))

    s.dispatch(10.0)

    result = s.finish(50.0)

    print('Queue wait:', result['queue_wait'])
    print('Execution time:', result['execution_time'])
    print('Turnaround time:', result['turnaround_time'])

    assert result['queue_wait'] == 5.0
    assert result['execution_time'] == 40.0
    assert result['turnaround_time'] == 45.0
    assert len(s.completed) == 1


def test_failed_job():

    s = JobScheduler()

    s.submit(job('J01', 'A', 3, 11.0))

    s.dispatch(0.0)

    s.finish(60.0, success=False)

    assert len(s.failed) == 1
    assert len(s.completed) == 0
    assert s.active is None

    print('Failed delivery recorded correctly')


tests = [
    ('Priority ordering', test_priority),
    ('Shortest-distance tie-break', test_distance),
    ('Arrival-order tie-break', test_fifo),
    ('Non-preemptive scheduling', test_nonpreemptive),
    ('Future request availability', test_future_arrival),
    ('Scheduling metrics', test_metrics),
    ('Failed job accounting', test_failed_job)
]

passed = 0

for name, function in tests:

    print('\n' + '=' * 50)
    print(name)
    print('=' * 50)

    try:

        function()

        print('RESULT: PASS')
        passed += 1

    except Exception as exc:

        print(f'RESULT: FAIL - {exc}')

print('\n' + '=' * 50)
print(f'Scheduler tests passed: {passed}/{len(tests)}')
print('=' * 50)

sys.exit(0 if passed == len(tests) else 1)
