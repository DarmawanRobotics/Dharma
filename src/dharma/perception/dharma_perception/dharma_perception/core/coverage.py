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

    def contains(self, azimuth: np.ndarray) -> np.ndarray:
        """Return True for the base frame azimuths the sensor sees (its mount offset ignored)."""
        azimuth = np.asarray(azimuth, dtype=float)
        span = self.angle_max - self.angle_min
        if span >= FULL_CIRCLE - EDGE:
            return np.ones(azimuth.shape, dtype=bool)
        rays = np.stack((np.cos(azimuth), np.sin(azimuth), np.zeros(azimuth.shape)), axis=-1)
        local = rays @ np.asarray(self.rotation, dtype=float)  # base -> sensor: R^T per row
        angle = np.arctan2(local[..., 1], local[..., 0])
        return np.mod(angle - self.angle_min, FULL_CIRCLE) <= span


def unseen(layout: SectorLayout, coverages: Sequence[Coverage | None]) -> np.ndarray:
    """Return True for the sectors that no coverage sees whole (None: the full circle)."""
    if not coverages or any(c is None for c in coverages):
        return np.zeros(layout.num_sectors, dtype=bool)
    start = layout.angle_min + np.arange(layout.num_sectors) * layout.increment
    width = layout.increment
    samples = np.stack((start + EDGE, start + width / 2.0, start + width - EDGE), axis=-1)
    seen = np.zeros(samples.shape, dtype=bool)
    for coverage in coverages:
        seen |= coverage.contains(samples)
    return ~seen.all(axis=-1)
