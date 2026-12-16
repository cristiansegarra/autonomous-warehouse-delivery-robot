import math
import json
import numpy as np

from pathlib import Path


class ScanMatcher:

    def __init__(self, config_path):

        layout = json.loads(
            Path(config_path).read_text()
        )

        self.obstacles = layout['obstacles']

        # Disabled by default to preserve previous behavior.
        self.trim_fraction = 0.0
        self.min_inlier_fraction = 0.75
        self.inlier_tolerance = 0.12

    def search(
        self,
        points,
        center,
        xy_step,
        xy_n,
        angle_step,
        angle_n
    ):

        px, py = points.T

        cx, cy, cyaw = center

        offsets = (
            np.arange(-xy_n, xy_n + 1)
            * xy_step
        )

        gx, gy = np.meshgrid(
            cx + offsets,
            cy + offsets
        )

        gx = gx.ravel()[:, None]
        gy = gy.ravel()[:, None]

        best_score = float('inf')
        best_pose = center

        for k in range(
            -angle_n, angle_n + 1
        ):

            yaw = (
                cyaw
                + math.radians(k * angle_step)
            )

            c = math.cos(yaw)
            s = math.sin(yaw)

            # Transform measured LiDAR points
            # into candidate map coordinates.
            wx = gx + c * px - s * py
            wy = gy + s * px + c * py

            distances = np.full(
                wx.shape, np.inf
            )

            # Find the closest known surface.
            for obj in self.obstacles:

                qx = (
                    np.abs(wx - obj['x'])
                    - obj['length'] / 2
                )

                qy = (
                    np.abs(wy - obj['y'])
                    - obj['width'] / 2
                )

                outside = np.hypot(
                    np.maximum(qx, 0),
                    np.maximum(qy, 0)
                )

                inside = np.minimum(
                    np.maximum(qx, qy), 0
                )

                distance = np.abs(
                    outside + inside
                )

                distances = np.minimum(
                    distances, distance
                )

            # Limit the influence of unmatched
            # points and unexpected obstacles.
            squared = np.minimum(
                distances, 0.25
            ) ** 2

            if self.trim_fraction > 0.0:

                # Retain the smallest map residuals.
                count = squared.shape[1]

                keep = max(
                    1,
                    math.ceil(
                        count * (1.0-self.trim_fraction)
                    )
                )

                trimmed = np.partition(
                    squared,
                    keep-1,
                    axis=1
                )[:, :keep]

                scores = np.mean(
                    trimmed,
                    axis=1
                )

                # Reject candidates without enough
                # measurements supporting the static map.
                support = np.mean(
                    distances <= self.inlier_tolerance,
                    axis=1
                )

                scores[
                    support < self.min_inlier_fraction
                ] = np.inf

            else:

                # Original localization objective.
                scores = np.mean(
                    squared,
                    axis=1
                )

            index = int(np.argmin(scores))

            if scores[index] < best_score:

                best_score = float(scores[index])

                best_pose = (
                    float(gx[index, 0]),
                    float(gy[index, 0]),
                    yaw
                )

        return best_pose, best_score

    def match(self, points, prior):

        points = np.asarray(
            points, dtype=float
        )

        if len(points) < 60:

            raise RuntimeError(
                'Insufficient LiDAR measurements'
            )

        # Use every second LiDAR point.
        points = points[::2]

        # Coarse search:
        # +/- 0.60 m and +/- 18 degrees.
        pose, score = self.search(
            points,
            prior,
            xy_step=0.10,
            xy_n=6,
            angle_step=3.0,
            angle_n=6
        )

        # Intermediate refinement.
        pose, score = self.search(
            points,
            pose,
            xy_step=0.025,
            xy_n=4,
            angle_step=1.0,
            angle_n=3
        )

        # Fine refinement.
        pose, score = self.search(
            points,
            pose,
            xy_step=0.005,
            xy_n=4,
            angle_step=0.25,
            angle_n=4
        )

        x, y, yaw = pose

        yaw = math.atan2(
            math.sin(yaw),
            math.cos(yaw)
        )

        return (
            (x, y, yaw),
            math.sqrt(score)
        )
