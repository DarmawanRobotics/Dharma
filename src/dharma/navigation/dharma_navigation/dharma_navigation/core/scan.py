"""Sector scans without ROS; a NaN or BLOCKED range has no data, +inf or >= range_max is free."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_utils.robot import Footprint
from dharma_utils.safety import BLOCKED_RANGE, SectorPoints, sector_points, unseen_points

RAY_STEP = math.radians(5.0)  # widest angle between two rays through an uncovered part
NO_POINTS = np.zeros((0, 2))
STATIC_GAP_M = 1e-3  # a scan range nearer than the moving one by more: a static obstacle
GEOMETRY_TOLERANCE = 1e-6  # angle_min, angle_increment, range_max of two scans that match


@dataclass(frozen=True)
class SectorView:
    """Obstacle points of the seen sectors and points on every direction without data."""

    points: np.ndarray
    centres: np.ndarray
    unseen: np.ndarray
    seen: bool


@dataclass(frozen=True)
class StaticView:
    """The seen obstacles split into known static ones and the rest (perception/safety_moving)."""

    points: np.ndarray  # static: sector centres and edges
    centres: np.ndarray  # static: sector centres
    moving_points: np.ndarray  # every other seen obstacle (and one behind a static one)
    moving_centres: np.ndarray

    @staticmethod
    def of_points(static: np.ndarray, moving: np.ndarray) -> StaticView:
        """Build from obstacle points without sectors (a point cloud: centres are the points)."""
        static = np.asarray(static, dtype=float).reshape(-1, 2)
        moving = np.asarray(moving, dtype=float).reshape(-1, 2)
        return StaticView(static, static, moving, moving)

    @property
    def any_static(self) -> bool:
        """True when some obstacle is known static."""
        return len(self.centres) > 0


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
        unseen = unseen_points(footprint, self.unseen_angles(), reach)
        if not self.valid or self.blocked().all():
            return SectorView(NO_POINTS, NO_POINTS, unseen, False)
        return SectorView(self.points().points, self.points(edges=False).points, unseen, True)

    def cleaned(self) -> np.ndarray:
        """Return the ranges with sectors without data at 0, the rest (+inf too) <= range_max."""
        r = self.ranges
        return np.where(self.blocked(), 0.0, np.minimum(np.nan_to_num(r), self.range_max))

    def matches(self, other: SectorScanData) -> bool:
        """Return True when other has the same sectors (angles, range_max, number of ranges)."""
        mine = (self.angle_min, self.angle_increment, self.range_max)
        theirs = (other.angle_min, other.angle_increment, other.range_max)
        same = all(abs(a - b) <= GEOMETRY_TOLERANCE for a, b in zip(mine, theirs))
        return same and len(self.ranges) == len(other.ranges) and self.valid

    def split(self, moving: SectorScanData) -> tuple[SectorScanData, SectorScanData] | None:
        """Return (moving, static) scans of this one by its moving scan; None: no match."""
        # moving: perception/safety_moving, the nearest obstacle per sector that is not known
        # static. A sector whose range is nearer than its moving range has a static obstacle at
        # this range (and the moving one, if any, behind it); every other sector (no data
        # either way, free, or as near) is left to the moving scan, as it is here
        if not self.matches(moving):
            return None
        r, m = self.ranges, moving.ranges
        with np.errstate(invalid='ignore'):  # NaN compares False
            seen = ~self.blocked() & ~moving.blocked() & (r < self.range_max - 1e-3)
            static = seen & (r < m - STATIC_GAP_M)
        rest = SectorScanData(self.angle_min, self.angle_increment, self.range_max,
                              np.where(static, m, r))  # fmt: skip
        still = SectorScanData(self.angle_min, self.angle_increment, self.range_max,
                               np.where(static, r, math.inf))  # fmt: skip
        return rest, still

    def static_view(self, moving: SectorScanData) -> StaticView | None:
        """Return the seen obstacles split by the moving scan; None when it does not match."""
        split = self.split(moving)
        if split is None:
            return None
        rest, still = split
        return StaticView(
            still.points().points,
            still.points(edges=False).points,
            rest.points().points,
            rest.points(edges=False).points,
        )
