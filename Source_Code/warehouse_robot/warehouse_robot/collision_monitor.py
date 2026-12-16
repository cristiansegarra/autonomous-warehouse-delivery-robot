import copy
import threading
import time
import subprocess

from functools import partial

from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.clock_pb2 import Clock


class CollisionMonitor:

    OBSTACLES = (
        'north_wall',
        'south_wall',
        'east_wall',
        'west_wall',
        'rack_1',
        'rack_2',
        'forklift_1',
        'forklift_2'
    )

    TARGETS = {
        'delivery_robot',
        'delivery_payload'
    }

    def __init__(self, event_gap=0.10):

        self.event_gap = event_gap
        self.lock = threading.Lock()

        self.events = []
        self.latest_events = {}
        self.errors = []

        self.sim_time = None
        self.last_clock_wall = None

        self.received_messages = 0
        self.contact_records = 0
        self.ignored_records = 0

        self.node = Node()

        self.topics = [
            f'/evaluation/contacts/{name}'
            for name in self.OBSTACLES
        ]

        available = subprocess.check_output(
            ['gz', 'topic', '-l'],
            text=True,
            timeout=10
        ).splitlines()

        for topic in self.topics:

            if topic not in available:

                raise RuntimeError(
                    f'Missing contact topic: {topic}'
                )

        for obstacle, topic in zip(
            self.OBSTACLES, self.topics
        ):

            callback = partial(
                self.contact_callback,
                obstacle
            )

            if not self.node.subscribe(
                Contacts, topic, callback
            ):

                raise RuntimeError(
                    f'Subscription failed: {topic}'
                )

            print(f'[MONITOR] Subscribed: {topic}')

        if not self.node.subscribe(
            Clock,
            '/world/warehouse/clock',
            self.clock_callback
        ):

            raise RuntimeError(
                'Clock subscription failed'
            )

    def clock_callback(self, msg):

        with self.lock:

            stamp = (
                msg.sim.sec
                + msg.sim.nsec * 1e-9
            )

            if (
                self.sim_time is not None
                and stamp < self.sim_time
            ):

                self.errors.append(
                    'Simulation clock reset'
                )

            self.sim_time = stamp
            self.last_clock_wall = time.monotonic()

    def contact_callback(self, obstacle, msg):

        with self.lock:

            try:

                self.received_messages += 1

                for contact in msg.contact:

                    first = contact.collision1.name
                    second = contact.collision2.name

                    first_parts = set(first.split('::'))
                    second_parts = set(second.split('::'))

                    relevant = (
                        (
                            obstacle in first_parts
                            and self.TARGETS & second_parts
                        )
                        or (
                            obstacle in second_parts
                            and self.TARGETS & first_parts
                        )
                    )

                    if not relevant:

                        self.ignored_records += 1
                        continue

                    self.contact_records += 1

                    stamp = (
                        contact.header.stamp.sec
                        + contact.header.stamp.nsec * 1e-9
                    )

                    depth = max(
                        contact.depth,
                        default=0.0
                    )

                    event = self.latest_events.get(
                        obstacle
                    )

                    if (
                        event is not None
                        and stamp < event['end']
                    ):

                        self.errors.append(
                            'Out-of-order contact timestamp'
                        )

                        continue

                    if (
                        event is None
                        or stamp - event['end']
                        > self.event_gap
                    ):

                        event = {
                            'id': len(self.events) + 1,
                            'obstacle': obstacle,
                            'start': stamp,
                            'end': stamp,
                            'records': 0,
                            'max_depth': 0.0,
                            'collision_pairs': set()
                        }

                        self.events.append(event)

                        self.latest_events[
                            obstacle
                        ] = event

                        print(
                            f'[COLLISION] Event '
                            f'{event["id"]}'
                            f' | {obstacle}'
                            f' | Time: {stamp:.3f} s',
                            flush=True
                        )

                    event['end'] = stamp
                    event['records'] += 1

                    event['max_depth'] = max(
                        event['max_depth'],
                        depth
                    )

                    event['collision_pairs'].add(
                        tuple(sorted((first, second)))
                    )

            except Exception as error:

                self.errors.append(str(error))

    def check_health(self):

        with self.lock:

            if self.errors:

                raise RuntimeError(
                    self.errors[0]
                )

            if self.last_clock_wall is None:

                raise RuntimeError(
                    'No Gazebo clock received'
                )

            if (
                time.monotonic()
                - self.last_clock_wall > 1.0
            ):

                raise RuntimeError(
                    'Gazebo monitoring clock stale'
                )

    def summary(self):

        with self.lock:

            events = copy.deepcopy(self.events)

            for event in events:

                event['duration'] = (
                    event['end'] - event['start']
                )

                event['collision_pairs'] = sorted(
                    event['collision_pairs']
                )

            return {
                'monitored_topics': len(self.topics),
                'received_messages': self.received_messages,
                'contact_records': self.contact_records,
                'ignored_records': self.ignored_records,
                'collision_events': len(events),
                'simulation_time': self.sim_time,
                'monitor_errors': list(self.errors),
                'events': events
            }
