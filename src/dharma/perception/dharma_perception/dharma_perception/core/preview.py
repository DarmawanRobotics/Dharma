"""The thinned copy of each cloud (perception/cloud_preview) that viewers take instead of it."""

from __future__ import annotations

import numpy as np


def spread(count: int, keep: int) -> np.ndarray:
    """Return at most keep indexes spread evenly over range(count), first and last kept."""
    if count <= keep:
        return np.arange(count, dtype=np.int64)
    if keep <= 1:
        return np.zeros(max(keep, 0), dtype=np.int64)
    return np.arange(keep, dtype=np.int64) * (count - 1) // (keep - 1)


def thin(xyz: np.ndarray, keep: int) -> np.ndarray:
    """Return at most keep of the (N, 3) points, spread evenly over their order, as float32."""
    points = np.asarray(xyz).reshape(-1, 3)
    return points[spread(len(points), keep)].astype(np.float32, copy=False)
