import heapq
import json
import math
from pathlib import Path


class AStarPlanner:

    def __init__(self, config_path, clearance=0.32):
        self.layout = json.loads(
            Path(config_path).read_text()
        )

        self.resolution = self.layout['resolution']
        self.clearance = clearance

        bounds = self.layout['bounds']

        self.xmin = math.ceil(
            bounds['xmin'] / self.resolution
        )
        self.xmax = math.floor(
            bounds['xmax'] / self.resolution
        )
        self.ymin = math.ceil(
            bounds['ymin'] / self.resolution
        )
        self.ymax = math.floor(
            bounds['ymax'] / self.resolution
        )

    def world_to_grid(self, point):
        return tuple(
            round(v / self.resolution)
            for v in point
        )

    def grid_to_world(self, cell):
        return tuple(
            v * self.resolution for v in cell
        )

    def is_free(self, cell, blocked_segments=()):
        i, j = cell

        # Check map boundaries.
        if not (
            self.xmin <= i <= self.xmax
            and self.ymin <= j <= self.ymax
        ):
            return False

        x, y = self.grid_to_world(cell)
        c = self.clearance

        # Inflate static obstacles by robot clearance.
        for obj in self.layout['obstacles']:
            if (
                abs(x - obj['x'])
                <= obj['length'] / 2 + c
                and abs(y - obj['y'])
                <= obj['width'] / 2 + c
            ):
                return False

        # Restrict narrow aisle travel to the centerline.
        aisle = self.layout['narrow_aisle']

        if (
            aisle['xmin'] <= x <= aisle['xmax']
            and aisle['ymin'] - c
            <= y <= aisle['ymax'] + c
            and i != 0
        ):
            return False

        # Temporarily close detected aisle segments.
        for lo, hi in blocked_segments:
            if (
                aisle['xmin'] - c
                <= x <= aisle['xmax'] + c
                and lo - c <= y <= hi + c
            ):
                return False

        return True

    @staticmethod
    def heuristic(a, b):
        # Manhattan distance.
        return (
            abs(a[0] - b[0])
            + abs(a[1] - b[1])
        )

    def plan(self, start, goal, blocked_segments=()):
        start = self.world_to_grid(start)
        goal = self.world_to_grid(goal)

        blocked_segments = tuple(blocked_segments)

        if not self.is_free(start, blocked_segments):
            return []

        if not self.is_free(goal, blocked_segments):
            return []

        h = self.heuristic(start, goal)

        frontier = [(h, h, 0, start)]

        costs = {start: 0}
        parents = {start: None}

        while frontier:
            _, _, g, current = heapq.heappop(
                frontier
            )

            # Ignore outdated queue entries.
            if g != costs[current]:
                continue

            # Reconstruct the completed path.
            if current == goal:
                path = []

                while current is not None:
                    path.append(
                        self.grid_to_world(current)
                    )
                    current = parents[current]

                return path[::-1]

            # Four-neighbor movement.
            for dx, dy in (
                (1, 0),
                (-1, 0),
                (0, 1),
                (0, -1)
            ):
                nxt = (
                    current[0] + dx,
                    current[1] + dy
                )

                if not self.is_free(
                    nxt, blocked_segments
                ):
                    continue

                new_g = g + 1

                if new_g < costs.get(nxt, math.inf):
                    costs[nxt] = new_g
                    parents[nxt] = current

                    h = self.heuristic(nxt, goal)
                    f = new_g + h

                    heapq.heappush(
                        frontier,
                        (f, h, new_g, nxt)
                    )

        # No valid route.
        return []

    def length(self, path):
        return sum(
            math.dist(a, b)
            for a, b in zip(path, path[1:])
        )


def corners(path):
    # Retain only endpoints and direction changes.

    if len(path) < 3:
        return list(path)

    result = [path[0]]

    for a, b, c in zip(
        path, path[1:], path[2:]
    ):
        direction_1 = (
            b[0] - a[0],
            b[1] - a[1]
        )

        direction_2 = (
            c[0] - b[0],
            c[1] - b[1]
        )

        if direction_1 != direction_2:
            result.append(b)

    result.append(path[-1])

    return result
