"""Which azimuths a sensor sees: a sector no usable sensor covers is BLOCKED (pure)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np

from dharma_perception.core.sectors import FULL_CIRCLE, SectorLayout

EDGE = 1e-6  # the sector edges are sampled this far inside the sector (rad)


@dataclass(frozen=True)
class Coverage:
    """An azimuth interval (rad) in the sensor frame and the sensor -> base rotation (3x3)."""

    angle_min: float
    angle_max: float
    rotation: np.ndarray
    gaps: tuple[tuple[float, float], ...] = ()  # intervals inside it the sensor does not see

    def contains(self, azimuth: np.ndarray) -> np.ndarray:
        """Return True for the base frame azimuths the sensor sees (its mount offset ignored)."""
        azimuth = np.asarray(azimuth, dtype=float)
        span = self.angle_max - self.angle_min
        if span >= FULL_CIRCLE - EDGE:
            return np.ones(azimuth.shape, dtype=bool)
        return np.mod(self._local(azimuth) - self.angle_min, FULL_CIRCLE) <= span

    def missed(self, azimuth: np.ndarray) -> np.ndarray:
        """Return True for the base frame azimuths inside a gap (rays without a valid range)."""
        azimuth = np.asarray(azimuth, dtype=float)
        angle, out = self._local(azimuth), np.zeros(azimuth.shape, dtype=bool)
        for low, high in self.gaps:
            out |= np.mod(angle - low, FULL_CIRCLE) <= high - low
        return out

    def _local(self, azimuth: np.ndarray) -> np.ndarray:
        """Return the sensor frame azimuths of base frame azimuths."""
        rays = np.stack((np.cos(azimuth), np.sin(azimuth), np.zeros(azimuth.shape)), axis=-1)
        local = rays @ np.asarray(self.rotation, dtype=float)  # base -> sensor: R^T per row
        return np.arctan2(local[..., 1], local[..., 0])


def returned(layout: SectorLayout, azimuth: np.ndarray) -> np.ndarray:
    """Return True for the sectors that hold at least one of the base frame azimuths (rad)."""
    rel = np.mod(np.asarray(azimuth, dtype=float) - layout.angle_min, FULL_CIRCLE)
    rel = rel[rel < layout.fov]
    idx = np.minimum((rel / layout.increment).astype(np.int64), layout.num_sectors - 1)
    return np.bincount(idx, minlength=layout.num_sectors) > 0


def unseen(
    layout: SectorLayout,
    coverages: Sequence[Coverage | None],
    returns: Sequence[np.ndarray] | None = None,
) -> np.ndarray:
    """Return True for the sectors no set sees (no coverage: all, or with returns its returns)."""
    if not coverages or (returns is None and any(c is None for c in coverages)):
        return np.zeros(layout.num_sectors, dtype=bool)
    start = layout.angle_min + np.arange(layout.num_sectors) * layout.increment
    width = layout.increment
    samples = np.stack((start + EDGE, start + width / 2.0, start + width - EDGE), axis=-1)
    seen = np.zeros(samples.shape, dtype=bool)  # per sample: a sector split between sensors
    for i, coverage in enumerate(coverages):
        if coverage is None:
            seen |= returned(layout, returns[i])[:, None]
        else:  # a sector whose every sample lies in a gap: all its rays without a range
            blind = coverage.missed(samples).all(axis=-1, keepdims=True)
            seen |= coverage.contains(samples) & ~blind
    return ~seen.all(axis=-1)
