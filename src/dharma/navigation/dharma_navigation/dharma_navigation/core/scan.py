"""Sector scans without ROS; a NaN or BLOCKED range has no data, +inf or >= range_max is free."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

import numpy as np

from dharma_utils.robot import Footprint
from dharma_utils.safety import ALLOWANCE_M, BLOCKED_RANGE, SectorPoints, sector_points

UNSEEN_STEP = 0.05  # m between the points on a ray without data
UNSEEN_GAP = ALLOWANCE_M + 0.01  # m from the body edge: past what may stand beside the body
RAY_STEP = math.radians(5.0)  # widest angle between two rays through an uncovered part
NO_POINTS = np.zeros((0, 2))


@dataclass(frozen=True)
class SectorView:
    """Obstacle points of the seen sectors and points on every direction without data."""

    points: np.ndarray
    centres: np.ndarray
    unseen: np.ndarray
    seen: bool


@dataclass(frozen=True, eq=False)
class SectorScanData:
    """Nearest obstacle per sector, robot frame; sector i is centred at min + (i + 0.5) inc."""

    angle_min: float
    angle_increment: float
    range_max: float
    ranges: np.ndarray

    @staticmethod
    def of(angle_min: float, angle_increment: float, range_max: float, ranges) -> SectorScanData:
        """Build from message fields."""
        return SectorScanData(
            float(angle_min), float(angle_increment), float(range_max), np.asarray(ranges, float)
        )

    @property
    def angles(self) -> np.ndarray:
        """Centre angle of every sector (rad)."""
        return self.angle_min + (np.arange(len(self.ranges)) + 0.5) * self.angle_increment

    def points(self, edges: bool = True) -> SectorPoints:
        """Return the obstacle points (edges: at both sector edges too) and blocked sectors."""
        args = (self.angle_increment, self.ranges, self.range_max)
        centre = sector_points(self.angle_min, *args)
        if not edges:
            return centre
        half = 0.5 * self.angle_increment
        lo = sector_points(self.angle_min - half, *args)
        hi = sector_points(self.angle_min + half, *args)
        return SectorPoints(
            np.vstack((centre.points, lo.points, hi.points)), centre.blocked, centre.full_circle
        )

    @property
    def valid(self) -> bool:
        """True when the scan has sectors and finite, non-zero angles."""
        values = (self.angle_min, self.angle_increment)
        return len(self.ranges) > 0 and all(map(math.isfinite, values)) and values[1] != 0.0

    def blocked(self) -> np.ndarray:
        """Return the mask of the sectors without data (NaN or BLOCKED, -inf too; +inf is free)."""
        with np.errstate(invalid='ignore'):  # NaN is blocked (numpy 1.14 warns)
            return np.isnan(self.ranges) | (self.ranges <= BLOCKED_RANGE)

    def unseen_angles(self) -> np.ndarray:
        """Return ray angles (rad) through every blocked sector and every uncovered direction."""
        n, inc = len(self.ranges), self.angle_increment
        if not self.valid:
            return np.arange(0.0, 2.0 * math.pi, RAY_STEP)  # nothing is known to be seen
        centres = self.angles[self.blocked()]
        rays = (centres[:, None] + np.array([-0.5, 0.0, 0.5])[None, :] * inc).ravel()
        gap = 2.0 * math.pi - abs(inc) * n
        if gap > abs(inc):  # short by less than a sector: full, as for sector_points
            k = max(2, math.ceil(gap / RAY_STEP) + 1)
            start = self.angle_min + n * inc
            rays = np.concatenate((rays, start + math.copysign(1.0, inc) * np.linspace(0, gap, k)))
        return rays

    def view(self, footprint: Footprint, reach: float) -> SectorView:
        """Return the seen obstacles and points up to reach (m) beyond the body where unseen."""
        angles = self.unseen_angles()
        g = UNSEEN_GAP
        grown = replace(footprint, front=footprint.front + g, rear=footprint.rear + g,
                        half_width=footprint.half_width + g)  # fmt: skip
        edge = body_extent(grown, angles)
        steps = np.arange(0.0, reach + UNSEEN_STEP, UNSEEN_STEP)
        radii = edge[:, None] + steps[None, :]
        rays = np.broadcast_to(angles[:, None], radii.shape)
        unseen = np.column_stack(((radii * np.cos(rays)).ravel(), (radii * np.sin(rays)).ravel()))
        if not self.valid or self.blocked().all():
            return SectorView(NO_POINTS, NO_POINTS, unseen, False)
        return SectorView(self.points().points, self.points(edges=False).points, unseen, True)

    def cleaned(self) -> np.ndarray:
        """Return the ranges with sectors without data at 0, the rest (+inf too) <= range_max."""
        r = self.ranges
        return np.where(self.blocked(), 0.0, np.minimum(np.nan_to_num(r), self.range_max))


def body_extent(footprint: Footprint, angles: np.ndarray) -> np.ndarray:
    """Return the distance from base_link to the footprint edge along every angle."""
    c, s = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore'):
        ahead = np.where(c < 0.0, -footprint.rear / c, math.inf)
        along = np.where(c > 0.0, footprint.front / c, ahead)
        across = np.where(np.abs(s) > 1e-12, footprint.half_width / np.abs(s), math.inf)
    return np.minimum(along, across)
