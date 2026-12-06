"""laserscan adapter: a 2D sensor_msgs/LaserScan as points in its scan plane."""

from __future__ import annotations

import numpy as np
from sensor_msgs.msg import LaserScan

from dharma_perception.inputs.base import INPUTS, Cloud, InputAdapter
from dharma_utils.ros.time import to_sec


@INPUTS.register('laserscan')
class LaserScanInput(InputAdapter):
    """Reads the ranges of a LaserScan within range_min..range_max as z = 0 points."""

    def message_type(self) -> type:
        """Return sensor_msgs/LaserScan."""
        return LaserScan

    def read(self, msg: LaserScan) -> Cloud:
        """Return frame, stamp and the points of the valid ranges (none: blind, not free)."""
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        with np.errstate(invalid='ignore'):  # NaN ranges compare false and are dropped
            valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        r, a = ranges[valid], angles[valid]
        xyz = np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(len(r))))
        return Cloud(msg.header.frame_id, to_sec(msg.header.stamp), xyz)
