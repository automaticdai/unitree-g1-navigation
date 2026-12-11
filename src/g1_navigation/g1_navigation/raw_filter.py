"""ROS-free part of raw_obstacles: one raw scan -> obstacle points."""
import numpy as np
from .geometry import apply


class RawObstacleFilter:
    """ROS-free: sensor-frame points -> obstacle points in base_footprint."""

    def __init__(self, base_to_sensor, lower, upper, min_z, max_z, max_range, min_points=30):
        self.base_to_sensor = np.asarray(base_to_sensor, float)
        self.lower, self.upper = np.asarray(lower, float), np.asarray(upper, float)
        self.min_z, self.max_z, self.max_range, self.min_points = min_z, max_z, max_range, min_points
        values = np.r_[self.lower, self.upper, min_z, max_z, max_range]
        if (self.base_to_sensor.shape != (4, 4) or self.lower.shape != (3,) or self.upper.shape != (3,)
                or not np.isfinite(values).all() or np.any(self.lower >= self.upper)
                or not 0 <= min_z < max_z or max_range <= 0):
            raise ValueError('Invalid mount, self-filter, obstacle height, or range configuration')

    def __call__(self, points):
        points = np.asarray(points, float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        norm = np.linalg.norm(points, axis=1)
        # Livox reports no-return beams as zeros; they are not obstacles.
        points = points[(norm > 0.05) & (norm <= self.max_range)]
        if len(points) < self.min_points:
            raise ValueError('Too few finite LiDAR returns')
        base = apply(self.base_to_sensor, points)
        body = np.all((base >= self.lower) & (base <= self.upper), axis=1)
        base = base[~body]
        return base[(base[:, 2] >= self.min_z) & (base[:, 2] <= self.max_z)]
