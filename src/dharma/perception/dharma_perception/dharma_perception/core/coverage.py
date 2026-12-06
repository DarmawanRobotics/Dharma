"""Which sectors a 2D scan's rays see from its mount: the others are BLOCKED, not free (pure)."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math

import numpy as np

from dharma_perception.core.sectors import FULL_CIRCLE, SectorLayout
from dharma_utils.robot import Footprint

EDGE = 1e-6  # the sector edges are sampled this far inside the sector (rad), the body (m)
AZIMUTHS = 5  # samples across a sector
RADII = 6  # samples along each of them, from the body out to range_max


@dataclass(frozen=True, eq=False)
class Rays:
    """The rays of a scan (rad, sensor frame, scan order): which have a range, which a point."""

    angles: np.ndarray
    seen: np.ndarray  # a range: a point, or free space up to range_max (evidence)
    hit: np.ndarray  # a point: the scan's points are those of these rays, in ray order
    reach: float = math.inf  # the scanner's range_max (m): no free space is seen beyond it

    @staticmethod
    def of_scan(
        angles: np.ndarray,
        seen: np.ndarray,
        hit: np.ndarray | None = None,
        reach: float = math.inf,
    ):
        """Return the Rays of a scan (hit: the seen ones by default); None: no ray."""
        angles = np.asarray(angles, dtype=float)
        if len(angles) == 0:
            return None
        seen = np.asarray(seen, dtype=bool)
        hit = seen if hit is None else np.asarray(hit, dtype=bool)
        return Rays(angles, seen, hit, float(reach))

    @property
    def half(self) -> float:
        """Half the increment: each ray covers this much on either side."""
        return abs(self.angles[1] - self.angles[0]) / 2.0 if len(self.angles) > 1 else 0.0

    @property
    def angle_min(self) -> float:
        """The lowest azimuth the rays cover."""
        return float(self.angles.min() - self.half)

    @property
    def angle_max(self) -> float:
        """The highest azimuth the rays cover."""
        return float(self.angles.max() + self.half)

    @property
    def gaps(self) -> tuple[tuple[float, float], ...]:
        """The runs of rays without a range: inside angle_min..angle_max, not seen."""
        a, half = self.angles, self.half
        edges = np.diff(np.concatenate(([0], (~self.seen).astype(np.int8), [0])))
        starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1) - 1
        return tuple(
            (float(min(a[i], a[j]) - half), float(max(a[i], a[j]) + half))
            for i, j in zip(starts, ends)
        )

    def losing(self, lost: np.ndarray) -> Rays:
        """Return these rays with the lost ones no longer seen (no evidence)."""
        return replace(self, seen=self.seen & ~np.asarray(lost, dtype=bool))


@dataclass(frozen=True, eq=False)
class Coverage:
    """The rays of one scan, its mount (sensor -> base, 4x4) and the robot body (self filter)."""

    rays: Rays
    mount: np.ndarray
    footprint: Footprint = field(default_factory=Footprint)
    margin: float = 0.0

    def unseen(self, layout: SectorLayout) -> np.ndarray:
        """Return True for the sectors partly outside the rays or inside the runs without one."""
        start = layout.angle_min + np.arange(layout.num_sectors) * layout.increment
        width = layout.increment
        steps = np.linspace(EDGE, width - EDGE, AZIMUTHS)
        azimuth = (start[:, None] + steps[None, :])[..., None]  # (sectors, azimuths, 1)
        local = self._local(azimuth, self._radii(azimuth, layout))
        r = self.rays
        span = r.angle_max - r.angle_min
        if not math.isfinite(span):  # a NaN or inf azimuth: no ray is placed, nothing is seen
            return np.ones(layout.num_sectors, dtype=bool)
        if 2.0 * r.half > width + EDGE:  # rays wider apart than a sector: one may lie between
            return np.ones(layout.num_sectors, dtype=bool)
        inside = np.ones(local.shape, dtype=bool)
        if span < FULL_CIRCLE - EDGE:
            inside = np.mod(local - r.angle_min, FULL_CIRCLE) <= span
        missed = np.zeros(local.shape, dtype=bool)
        for low, high in r.gaps:
            missed |= np.mod(local - low, FULL_CIRCLE) <= high - low
        axes = (1, 2)
        return ~inside.all(axis=axes) | missed.all(axis=axes)

    def reach(self, layout: SectorLayout) -> np.ndarray:
        """Return how far (m) from base_link each sector is seen: range_max from the mount."""
        start = layout.angle_min + np.arange(layout.num_sectors) * layout.increment
        azimuth = start[:, None] + np.linspace(EDGE, layout.increment - EDGE, AZIMUTHS)[None, :]
        mount = np.asarray(self.mount, dtype=float)
        far = self.rays.reach * abs(mount[2, 2])  # the shortest level reach of a tilted plane
        if not far >= 0.0:  # NaN or negative: no range is measured, nothing is seen (fail safe)
            return np.zeros(layout.num_sectors)
        if math.isinf(far):
            return np.full(layout.num_sectors, math.inf)
        x, y = mount[0, 3], mount[1, 3]
        along = x * np.cos(azimuth) + y * np.sin(azimuth)  # the mount offset along the azimuth
        square = along**2 - (x * x + y * y) + far * far
        d = np.where(square >= 0.0, along + np.sqrt(np.maximum(square, 0.0)), 0.0)
        return np.maximum(d, 0.0).min(axis=1)  # the nearest the sector's edge of view comes

    def _radii(self, azimuth: np.ndarray, layout: SectorLayout) -> np.ndarray:
        """Return the sample radii: from the body's edge (or range_min) out to range_max."""
        c, s = np.abs(np.cos(azimuth)), np.abs(np.sin(azimuth))
        f, m = self.footprint, self.margin
        along = np.where(np.cos(azimuth) > 0.0, f.front + m, f.rear + m)
        with np.errstate(divide='ignore'):
            edge = np.minimum(along / c, (f.half_width + m) / s)  # leaves the body here
        near = np.maximum(edge + EDGE, layout.range_min)
        far = np.maximum(near, layout.range_max)
        return near * (far / near) ** np.linspace(0.0, 1.0, RADII)  # denser near the body

    def _local(self, azimuth: np.ndarray, radius: np.ndarray) -> np.ndarray:
        """Return the sensor frame azimuths of base frame points (azimuth, radius)."""
        mount = np.asarray(self.mount, dtype=float)
        height = np.full(np.broadcast(azimuth, radius).shape, mount[2, 3])
        points = np.stack((radius * np.cos(azimuth), radius * np.sin(azimuth), height), axis=-1)
        local = (points - mount[:3, 3]) @ mount[:3, :3]  # base -> sensor: R^T (p - t) per row
        return np.arctan2(local[..., 1], local[..., 0])
