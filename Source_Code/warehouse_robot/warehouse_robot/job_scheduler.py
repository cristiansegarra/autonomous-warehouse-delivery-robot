import heapq

from dataclasses import dataclass


@dataclass(frozen=True)
class DeliveryJob:

    job_id: str
    station: str
    priority: int
    estimated_distance: float
    arrival_time: float


class JobScheduler:

    def __init__(self):

        self.queue = []
        self.active = None
        self.completed = []
        self.failed = []

        self.sequence = 0
        self.known_ids = set()

    def submit(self, job):

        if job.station not in ('A', 'B', 'C'):
            raise ValueError('Invalid workstation')

        if job.priority not in (1, 2, 3):
            raise ValueError('Invalid priority')

        if job.estimated_distance < 0:
            raise ValueError('Invalid distance')

        if job.job_id in self.known_ids:
            raise ValueError('Duplicate job ID')

        self.known_ids.add(job.job_id)

        heapq.heappush(
            self.queue,
            (
                job.priority,
                job.estimated_distance,
                job.arrival_time,
                self.sequence,
                job
            )
        )

        self.sequence += 1

    def dispatch(self, current_time):

        # Non-preemptive scheduling.
        if self.active is not None:
            return self.active

        # Select only jobs that have arrived.
        available = [
            item for item in self.queue
            if item[-1].arrival_time <= current_time
        ]

        if not available:
            return None

        selected = min(available)

        self.queue.remove(selected)
        heapq.heapify(self.queue)

        job = selected[-1]

        self.active = job
        self.started = current_time

        return job

    def finish(self, current_time, success=True):

        if self.active is None:
            raise RuntimeError('No active job')

        if current_time < self.started:
            raise ValueError('Invalid completion time')

        job = self.active

        result = {
            'job_id': job.job_id,
            'station': job.station,
            'priority': job.priority,
            'arrival_time': job.arrival_time,
            'start_time': self.started,
            'finish_time': current_time,
            'queue_wait': (
                self.started - job.arrival_time
            ),
            'execution_time': (
                current_time - self.started
            ),
            'turnaround_time': (
                current_time - job.arrival_time
            ),
            'success': success
        }

        if success:
            self.completed.append(result)
        else:
            self.failed.append(result)

        self.active = None

        return result

    def pending(self):

        return [
            item[-1]
            for item in sorted(self.queue)
        ]
