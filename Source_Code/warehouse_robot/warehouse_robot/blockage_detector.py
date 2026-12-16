import math


class BlockageDetector:

    def __init__(
        self,
        half_width=0.35,
        goal_margin=0.35
    ):

        self.half_width = half_width
        self.goal_margin = goal_margin

    def inspect(self, points, pose, goal):

        x, y, yaw = pose

        c = math.cos(yaw)
        s = math.sin(yaw)

        direction = 1 if goal[1] >= y else -1

        remaining = abs(goal[1] - y)

        candidates = []

        for px, py in points:

            # Convert LiDAR points into map coordinates.
            wx = x + c*px - s*py
            wy = y + s*px + c*py

            # Only inspect the central aisle.
            if abs(wx) > self.half_width:
                continue

            # Longitudinal distance along travel direction.
            ahead = direction * (wy - y)

            if ahead <= 0:
                continue

            # Ignore points outside the aisle segment.
            if not 0.0 <= wy <= 5.5:
                continue

            candidates.append(ahead)

        nearest = (
            min(candidates)
            if candidates else math.inf
        )

        limit = remaining + self.goal_margin

        blocking_points = [
            d for d in candidates
            if d <= limit
        ]

        return {
            'blocked': len(blocking_points) >= 3,
            'nearest': nearest,
            'remaining': remaining,
            'limit': limit,
            'blocking_points': len(blocking_points),
            'aisle_points': len(candidates)
        }
