"""Which azimuths a 2D scan's rays see: the sectors they miss are BLOCKED, not free (pure)."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from dharma_perception.core.sectors import FULL_CIRCLE, SectorLayout

EDGE = 1e-6  # the sector edges are sampled this far inside the sector (rad)


@dataclass(frozen=True)
class Rays:
    """The azimuths (rad, sensor frame) a scan's rays cover and the runs without a range."""

    angle_min: float
    angle_max: float
    gaps: tuple[tuple[float, float], ...] = ()  # inside angle_min..angle_max, not seen

    @staticmethod
    def of_scan(angles: np.ndarray, seen: np.ndarray) -> Rays | None:
        """Return the rays of a scan, each half an increment wide on either side; None: no ray."""
        angles = np.asarray(angles, dtype=float)
        if len(angles) == 0:
            return None
        half = abs(angles[1] - angles[0]) / 2.0 if len(angles) > 1 else 0.0
        edges = np.diff(np.concatenate(([0], (~np.asarray(seen)).astype(np.int8), [0])))
        starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1) - 1
        gaps = tuple(
            (float(min(angles[i], angles[j]) - half), float(max(angles[i], angles[j]) + half))
            for i, j in zip(starts, ends)
        )
        return Rays(float(angles.min() - half), float(angles.max() + half), gaps)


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
