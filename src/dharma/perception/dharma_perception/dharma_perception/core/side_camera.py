"""The side cameras' obstacles beside the body: which count, and their merge into a sector scan."""

# No LiDAR head sees the floor right beside an S10's body (visibility.body_band skips that band
# as known free); its side cameras do. With side_camera.enabled their fresh points within
# side_camera.max_distance of the body join perception/safety_scan as obstacles, so the band is
# skipped unless a camera sees something there. merge_points() only adds: a sector keeps the
# nearer of its range and its points', and a BLOCKED one stays BLOCKED. Pure (numpy only).

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_perception.core.band import body_distance
from dharma_perception.core.config import PerceptionConfig
from dharma_utils.robot import Footprint, RobotProfile

FULL_CIRCLE = 2.0 * math.pi
CIRCLE_TOL = 1e-4  # rad: sectors this close to 360 deg in all cover the circle (float32 fields)


def merge_points(ranges, angle_min: float, angle_increment: float, xy) -> np.ndarray:
    """Return ranges (float32, a copy), each sector the nearer of its range and its points'."""
    # The scan's conventions: sector i spans angle_min + [i, i + 1) * angle_increment (REP-103,
    # +CCW from x), a range is the distance from base_link, BLOCKED (0) is kept as it is and a
    # range never grows. Points outside the sectors (a scan narrower than 360 deg) are left out.
    out = np.array(ranges, dtype=np.float32)  # a copy
    p = np.asarray(xy, dtype=float).reshape(-1, 2)
    n, inc = len(out), float(angle_increment)
    if not len(p) or not n or not (math.isfinite(inc) and inc > 0.0):
        return out
    r = np.hypot(p[:, 0], p[:, 1])
    rel = np.mod(np.arctan2(p[:, 1], p[:, 0]) - float(angle_min), FULL_CIRCLE)
    circle = n * inc >= FULL_CIRCLE - CIRCLE_TOL
    valid = np.isfinite(r) & (circle | (rel < n * inc))
    idx = np.minimum((rel[valid] / inc).astype(np.int64), n - 1)
    nearest = np.full(n, np.inf, dtype=np.float32)
    np.minimum.at(nearest, idx, r[valid].astype(np.float32))
    with np.errstate(invalid='ignore'):
        merge = np.isfinite(nearest) & (out > 0.0)  # BLOCKED (and NaN) sectors stay
    out[merge] = np.minimum(out[merge], nearest[merge])
    return out


@dataclass(frozen=True)
class BesideBody:
    """The camera points that are obstacles: off the robot, within max_distance of the body."""

    body: Footprint  # the footprint grown by the self-filter bands
    parts: np.ndarray  # (N, 4) robot.body parts grown by filter.body_margin, x0 x1 y0 y1
    robot: Footprint  # the robot itself: a point on it (or on a part) is the robot
    robot_parts: np.ndarray
    max_distance: float

    @staticmethod
    def of(config: PerceptionConfig, robot: RobotProfile) -> BesideBody:
        """Return the body as the visibility model knows it (Seeing.body, Seeing.parts)."""
        f = config.filter
        own = robot.body.parts()[:, :4]
        parts = own + f.body_margin * np.array([-1.0, 1.0, -1.0, 1.0])
        body = f.body(robot.footprint)
        return BesideBody(body, parts, robot.footprint, own, config.side_camera.max_distance)

    def select(self, xy) -> np.ndarray:
        """Return the (N, 2) base xy points off the robot within max_distance of the body."""
        p = np.asarray(xy, dtype=float).reshape(-1, 2)
        p = p[np.isfinite(p).all(axis=1)]
        off = body_distance(p, self.robot, self.robot_parts) > 0.0
        near = body_distance(p, self.body, self.parts) <= self.max_distance
        return p[off & near]
