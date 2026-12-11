"""The floor a cloud sees: a plane fitted to the points near the nominal floor (pure)."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

FLOOR_WINDOWS = (0.06, 0.04, 0.02)  # m: floor candidates around the nominal floor, then the fit
FLOOR_MIN_POINTS = 100
FLOOR_FIT_POINTS = 8192  # of more candidates every n-th is fitted (a dense LiDAR cloud)
FLOOR_MIN_SPREAD = 0.1  # m: floor points spread less than this across: a line, not a floor


@dataclass(frozen=True)
class Floor:
    """The floor seen by the camera: height above the nominal floor h = a x + b y + c (level)."""

    a: float = 0.0
    b: float = 0.0
    c: float = 0.0
    fitted: bool = False
    note: str = ''  # why the nominal floor is kept

    def height(self, xy: np.ndarray) -> np.ndarray:
        """Return the floor height above the nominal floor at (N, 2) level base points."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        return self.a * xy[:, 0] + self.b * xy[:, 1] + self.c

    @property
    def tilt(self) -> float:
        """Angle between the floor and the nominal floor (rad)."""
        return math.atan(math.hypot(self.a, self.b))

    @property
    def mount_error_deg(self) -> tuple[float, float]:
        """Return how far the mount looks off its TF: (pitch, roll) in deg to add."""
        return math.degrees(math.atan(self.a)), -math.degrees(math.atan(self.b))


def fit_floor(xy: np.ndarray, height: np.ndarray, max_tilt: float, max_offset: float) -> Floor:
    """Fit the floor to the points near it; the nominal floor when no clear fit exists."""
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    height = np.asarray(height, dtype=float).reshape(-1)
    # 56k candidates near the S10 cost 3 ms a cloud on its RK3588; 8k fit the same plane
    # (2 mm apart at most within 1.5 m on its clouds, 10 mm of floor noise), counted as all
    every = max(1, -(-len(height) // FLOOR_FIT_POINTS))
    xy, height = xy[::every], height[::every]
    x, y = np.ascontiguousarray(xy[:, 0]), np.ascontiguousarray(xy[:, 1])
    floor = Floor()
    for window in FLOOR_WINDOWS:
        near = np.abs(height - (floor.a * x + floor.b * y + floor.c)) <= window
        count = int(np.count_nonzero(near)) * every
        if count < FLOOR_MIN_POINTS:
            return Floor(note=f'{count} floor points (min {FLOOR_MIN_POINTS})')
        xs, ys, zs = x[near], y[near], height[near]
        mx, my, mz = float(xs.mean()), float(ys.mean()), float(zs.mean())
        xs, ys, zs = xs - mx, ys - my, zs - mz
        cov = np.array([[xs @ xs, xs @ ys], [xs @ ys, ys @ ys]]) / len(xs)
        spread = math.sqrt(max(0.0, float(np.linalg.eigvalsh(cov)[0])))
        if spread < FLOOR_MIN_SPREAD:
            return Floor(note=f'floor points on a line ({spread:.2f} m across)')
        a, b = np.linalg.solve(cov, np.array([xs @ zs, ys @ zs]) / len(xs))
        floor = Floor(float(a), float(b), float(mz - a * mx - b * my), True)
    if floor.tilt > max_tilt:
        return Floor(note=f'fit tilted {math.degrees(floor.tilt):.1f} deg')
    if abs(floor.c) > max_offset:
        return Floor(note=f'fit {floor.c:+.2f} m off the floor under the robot')
    return floor
