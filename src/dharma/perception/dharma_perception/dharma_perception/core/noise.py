"""LiDAR noise (noise.*): points with too few neighbours, and fixed ghosts of a sensor."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from dharma_utils.config import param


@dataclass(frozen=True)
class NoiseConfig:
    """Points that are noise: too few neighbours, or in a box only a sensor ghost returns from."""

    min_points: int = param(
        1,
        min=1,
        max=1000,
        live=False,
        doc='a point needs this many points (itself included) around it; 1: off',
    )
    cell: float = param(
        0.10, min=0.02, max=1.0, unit='m', live=False, doc='cell size of the neighbourhood'
    )
    reach: float = param(
        2.0, min=0.1, max=10.0, unit='m', live=False, doc='farther points are all kept'
    )

    ghosts: tuple[float, ...] = param(
        (),
        live=False,
        unit='m',
        doc='base_link boxes x_min x_max y_min y_max z_min z_max where a sensor returns a ghost',
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        g = self.ghosts
        if len(g) % 6:
            return ['ghosts takes 6 numbers per box: x_min x_max y_min y_max z_min z_max']
        if any(g[i] >= g[i + 1] for i in range(0, len(g), 2)):
            return ['ghosts: every min must be below its max']
        return []


def in_ghosts(base: np.ndarray, ghosts: tuple[float, ...]) -> np.ndarray:
    """Return True for the (N, 3) base_link points inside one of the ghost boxes."""
    base = np.asarray(base, dtype=float).reshape(-1, 3)
    out = np.zeros(len(base), dtype=bool)
    for box in np.asarray(ghosts, dtype=float).reshape(-1, 3, 2):
        out |= ((base >= box[:, 0]) & (base <= box[:, 1])).all(axis=1)
    return out


def dense(xy: np.ndarray, cell: float, min_points: int, reach: float = 2.0) -> np.ndarray:
    """Return True for points with min_points in their 3 x 3 cells; beyond reach (m): all."""
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    out = np.ones(len(xy), dtype=bool)
    if min_points <= 1 or len(xy) == 0:
        return out
    near = np.flatnonzero((np.abs(xy) < reach).all(axis=1))
    if len(near) == 0:
        return out
    m = int(np.ceil(2.0 * reach / cell)) + 3  # one empty cell on every side
    ij = np.floor((xy[near] + reach) / cell).astype(np.int64) + 1
    ij = np.clip(ij, 1, m - 2)
    counts = np.bincount(ij[:, 0] * m + ij[:, 1], minlength=m * m).reshape(m, m)
    box = np.zeros((m, m), dtype=np.int64)  # the 3 x 3 sum around every inner cell
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            box[1:-1, 1:-1] += counts[1 + di : m - 1 + di, 1 + dj : m - 1 + dj]
    out[near] = box[ij[:, 0], ij[:, 1]] >= min_points
    return out
