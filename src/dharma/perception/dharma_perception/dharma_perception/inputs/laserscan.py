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
            seen = ranges != 0.0  # several 2D drivers report no return as 0.0: not a point
            valid = seen & (near | (ranges <= msg.range_max))
        r = np.where(near, msg.range_min, ranges)[valid]
        a = angles[valid]
        xyz = np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(len(r))))
        return Cloud(msg.header.frame_id, to_sec(msg.header.stamp), xyz, fov(angles), True)


def fov(angles: np.ndarray) -> tuple[float, float] | None:
    """Return the azimuths the rays cover, half an increment beyond the first and the last."""
    if len(angles) == 0:
        return None
    half = abs(angles[1] - angles[0]) / 2.0 if len(angles) > 1 else 0.0
    return float(angles.min() - half), float(angles.max() + half)
