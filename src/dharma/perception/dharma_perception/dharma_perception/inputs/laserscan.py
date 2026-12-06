"""laserscan adapter: a 2D sensor_msgs/LaserScan as points in its scan plane."""

from __future__ import annotations

import math

import numpy as np
from sensor_msgs.msg import LaserScan

from dharma_perception.core.coverage import Rays
from dharma_perception.inputs.base import INPUTS, BlindInputError, Cloud, InputAdapter
from dharma_utils.ros.time import to_sec

FULL_TURN = 2.0 * math.pi
ANGLE_TOLERANCE = 1e-4  # rad: the float32 rounding of a header's angles


def header_error(msg: LaserScan, n: int) -> str:
    """Return why the header of a scan of n rays is invalid ('' if valid): the one check."""
    return range_error(msg.range_min, msg.range_max) or angle_error(msg, n)


def range_error(near: float, far: float) -> str:
    """Return why range_min and range_max are invalid ('' if valid)."""
    limits = f'range_min {near}, range_max {far}'
    if not (math.isfinite(near) and math.isfinite(far)):
        return f'{limits}: range_min and range_max must be finite'
    if not 0.0 <= near < far:
        return f'{limits}: need 0 <= range_min < range_max'
    return ''


def angle_error(msg: LaserScan, n: int) -> str:
    """Return why the angles of a scan of n rays are invalid ('' if valid)."""
    a0, a1, step = msg.angle_min, msg.angle_max, msg.angle_increment
    angles = f'angle_min {a0}, angle_max {a1}, angle_increment {step}'
    if not (math.isfinite(a0) and math.isfinite(a1) and math.isfinite(step)):
        return f'{angles}: the angles must be finite'
    if step == 0.0:
        return f'{angles}: angle_increment must not be 0'
    if n and abs(a0 + step * (n - 1) - a1) > abs(step) + ANGLE_TOLERANCE:
        return f'{angles}: angle_max is not angle_min + angle_increment * {n - 1} rays'
    if abs(step) * max(n - 1, 0) > FULL_TURN + ANGLE_TOLERANCE:
        return f'{angles} over {n} ranges: the rays span more than a full turn'
    return ''


@INPUTS.register('laserscan')
class LaserScanInput(InputAdapter):
    """Reads a LaserScan up to range_max as z = 0 points (too close: range_min) and its rays."""

    def message_type(self) -> type:
        """Return sensor_msgs/LaserScan."""
        return LaserScan

    def read(self, msg: LaserScan) -> Cloud:
        """Return frame, stamp, the points of the ranges (none: blind, not free) and the rays."""
        ranges = np.asarray(msg.ranges, dtype=float)
        reason = header_error(msg, len(ranges))
        if reason:
            raise BlindInputError(reason)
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
