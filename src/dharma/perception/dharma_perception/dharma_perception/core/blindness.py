"""Blind LiDAR detection: too few points overall or in part of the field of view."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Blindness:
    """Whether a cloud is too sparse to trust, and why."""

    blind: bool
    reason: str = ''


def check_blind(
    xyz: np.ndarray,
    min_points: int,
    regions: int = 1,
    min_region_points: int = 0,
    keep: np.ndarray | None = None,
) -> Blindness:
    """Check a cloud (sensor frame), or its keep points: min_points, min_region_points a region."""
    xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
    count = len(xyz) if keep is None else int(np.count_nonzero(keep))
    if count < min_points:
        return Blindness(True, f'{count} points (min {min_points})')
    if min_region_points <= 0 or regions <= 1:
        if count < min_region_points:
            return Blindness(True, f'{count} points (min {min_region_points})')
        return Blindness(False)
    index = _region(xyz[:, 0], xyz[:, 1], regions)  # every point's, the kept ones counted
    counts = np.bincount(index if keep is None else index[keep], minlength=regions)
    worst = int(np.argmin(counts))
    if counts[worst] < min_region_points:
        start = math.degrees(-math.pi + worst * 2.0 * math.pi / regions)
        return Blindness(True, f'{counts[worst]} points in region {worst} (from {start:.0f} deg)')
    return Blindness(False)


def _region(x: np.ndarray, y: np.ndarray, regions: int) -> np.ndarray:
    """Return the azimuth region of each point, from -180 deg counterclockwise."""
    if regions == 4:  # the quarters by the signs alone: no arctan2 (a third of the check)
        back = (y < 0.0) | ((y == 0.0) & (x < 0.0))  # -180..0 deg; +180 is -180
        ahead = (x > 0.0) | ((x == 0.0) & (y == 0.0))  # -90..90 deg (0 at the origin)
        return np.where(back, np.where(x < 0.0, 0, 1), np.where(ahead, 2, 3))
    azimuth = np.mod(np.arctan2(y, x) + math.pi, 2.0 * math.pi)
    return np.minimum((azimuth / (2.0 * math.pi / regions)).astype(np.int64), regions - 1)
