"""laserscan adapter: a 2D sensor_msgs/LaserScan as points in its scan plane."""

from __future__ import annotations

import numpy as np
from sensor_msgs.msg import LaserScan

from dharma_perception.inputs.base import INPUTS, Cloud, InputAdapter
from dharma_utils.ros.time import to_sec


@INPUTS.register('laserscan')
class LaserScanInput(InputAdapter):
    """Reads a LaserScan up to range_max as z = 0 points (too close: range_min) and its fov."""

    def message_type(self) -> type:
        """Return sensor_msgs/LaserScan."""
        return LaserScan

    def read(self, msg: LaserScan) -> Cloud:
        """Return frame, stamp and the points of the ranges (none: blind, not free)."""
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        with np.errstate(invalid='ignore'):  # NaN compares false: dropped
            near = ranges < msg.range_min  # -inf (REP 117) or too close: an object at range_min
            seen = ~np.isnan(ranges) & (ranges != 0.0)  # NaN (REP 117: invalid), 0: no return
            valid = seen & (near | (ranges <= msg.range_max))
        r = np.where(near, msg.range_min, ranges)[valid]
        a = angles[valid]
        xyz = np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(len(r))))
        stamp = to_sec(msg.header.stamp)
        return Cloud(msg.header.frame_id, stamp, xyz, fov(angles), gaps(angles, seen), True)


def fov(angles: np.ndarray) -> tuple[float, float] | None:
    """Return the azimuths the rays cover, half an increment beyond the first and the last."""
    if len(angles) == 0:
        return None
    half = abs(angles[1] - angles[0]) / 2.0 if len(angles) > 1 else 0.0
    return float(angles.min() - half), float(angles.max() + half)


def gaps(angles: np.ndarray, seen: np.ndarray) -> tuple[tuple[float, float], ...]:
    """Return the azimuth intervals of the runs of rays without a valid range (NaN or 0)."""
    if len(angles) < 2 or seen.all():
        return ()
    half = abs(angles[1] - angles[0]) / 2.0
    edges = np.diff(np.concatenate(([0], (~seen).astype(np.int8), [0])))
    starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1) - 1
    return tuple(
        (float(min(angles[i], angles[j]) - half), float(max(angles[i], angles[j]) + half))
        for i, j in zip(starts, ends)
    )
