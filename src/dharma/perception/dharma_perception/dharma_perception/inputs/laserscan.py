"""laserscan adapter: a 2D sensor_msgs/LaserScan as points in its scan plane."""

from __future__ import annotations

import math

import numpy as np
from sensor_msgs.msg import LaserScan

from dharma_perception.core.coverage import Rays
from dharma_perception.inputs.base import INPUTS, BlindInputError, Cloud, InputAdapter
from dharma_utils.ros.time import to_sec


@INPUTS.register('laserscan')
class LaserScanInput(InputAdapter):
    """Reads a LaserScan up to range_max as z = 0 points (too close: range_min) and its rays."""

    def message_type(self) -> type:
        """Return sensor_msgs/LaserScan."""
        return LaserScan

    def read(self, msg: LaserScan) -> Cloud:
        """Return frame, stamp, the points of the ranges (none: blind, not free) and the rays."""
        if not (math.isfinite(msg.range_max) and msg.range_max > max(msg.range_min, 0.0)):
            limits = f'range_min {msg.range_min}, range_max {msg.range_max}'
            raise BlindInputError(f'{limits}: range_max must be finite and above range_min')
        ranges = np.asarray(msg.ranges, dtype=float)
        step = abs(msg.angle_increment)
        span = step * max(len(ranges) - 2, 0)  # a full turn may repeat its first azimuth
        if not (math.isfinite(msg.angle_min) and math.isfinite(step) and step > 0.0):
            raise BlindInputError(
                f'angle_min {msg.angle_min}, angle_increment {msg.angle_increment}: '
                'the angles must be finite and the increment not 0'
            )
        if span > 2.0 * math.pi + 1e-6:
            raise BlindInputError(
                f'angle_increment {msg.angle_increment} over {len(ranges)} ranges: '
                'the angles span more than a full turn'
            )
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        with np.errstate(invalid='ignore'):  # NaN compares false: dropped
            near = ranges < msg.range_min  # -inf (REP 117) or too close: an object at range_min
            inside = near | (ranges <= msg.range_max)
            valid = inside & (ranges != 0.0)  # NaN (REP 117: invalid), 0: no return
        # +inf (REP 117): nothing within range, free; a finite range above range_max is
        # discarded (sensor_msgs/LaserScan), often a driver's error code: no evidence
        seen = valid | np.isposinf(ranges)
        r = np.where(near, msg.range_min, ranges)[valid]
        a = angles[valid]
        xyz = np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros(len(r))))
        stamp = to_sec(msg.header.stamp)
        rays = Rays.of_scan(angles, seen, valid, msg.range_max)
        return Cloud(msg.header.frame_id, stamp, xyz, rays, planar=True)
