"""Which azimuths a 2D scan's rays see: the sectors they miss are BLOCKED, not free (pure)."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from dharma_perception.core.sectors import FULL_CIRCLE, SectorLayout

EDGE = 1e-6  # the sector edges are sampled this far inside the sector (rad)


@dataclass(frozen=True, eq=False)
class Rays:
    """The rays of a scan (rad, sensor frame, scan order): which have a range, which a point."""

    angles: np.ndarray
    seen: np.ndarray  # a range: a point, or free space up to range_max (evidence)
    hit: np.ndarray  # a point: the scan's points are those of these rays, in ray order

    @staticmethod
    def of_scan(angles: np.ndarray, seen: np.ndarray, hit: np.ndarray | None = None):
        """Return the Rays of a scan (hit: the seen ones by default); None: no ray."""
        angles = np.asarray(angles, dtype=float)
        if len(angles) == 0:
            return None
        seen = np.asarray(seen, dtype=bool)
        hit = seen if hit is None else np.asarray(hit, dtype=bool)
        return Rays(angles, seen, hit)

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


@dataclass(frozen=True)
class Coverage:
    """The rays of one scan and the sensor -> base rotation (3x3; the mount offset ignored)."""

    rays: Rays
    rotation: np.ndarray

    def unseen(self, layout: SectorLayout) -> np.ndarray:
        """Return True for the sectors partly outside the rays or wholly inside one gap."""
        start = layout.angle_min + np.arange(layout.num_sectors) * layout.increment
        width = layout.increment
        samples = np.stack((start + EDGE, start + width / 2.0, start + width - EDGE), axis=-1)
        local = self._local(samples)
        r = self.rays
        span = r.angle_max - r.angle_min
        inside = np.ones(samples.shape, dtype=bool)
        if span < FULL_CIRCLE - EDGE:
            inside = np.mod(local - r.angle_min, FULL_CIRCLE) <= span
        missed = np.zeros(samples.shape, dtype=bool)
        for low, high in r.gaps:
            missed |= np.mod(local - low, FULL_CIRCLE) <= high - low
        return ~inside.all(axis=-1) | missed.all(axis=-1)

    def _local(self, azimuth: np.ndarray) -> np.ndarray:
        """Return the sensor frame azimuths of base frame azimuths."""
        rays = np.stack((np.cos(azimuth), np.sin(azimuth), np.zeros(azimuth.shape)), axis=-1)
        local = rays @ np.asarray(self.rotation, dtype=float)  # base -> sensor: R^T per row
        return np.arctan2(local[..., 1], local[..., 0])
