"""Per sector, the distance where space stops being known free (perception/safety_unseen)."""

from __future__ import annotations

from typing import Callable, Union

import numpy as np

from dharma_perception.core.sectors import SectorLayout, kth_ranges
from dharma_utils.robot import Footprint

OnRobot = Union[Footprint, Callable[[np.ndarray], np.ndarray]]

RAYS_PER_SECTOR = 3  # bearings sampled across each sector: its edges are as near as its centre


def unseen_ranges(
    layout: SectorLayout,
    known_free: Callable[[np.ndarray], np.ndarray],
    body: OnRobot,
    step: float,
    contact: np.ndarray | None = None,
    k: int = 1,
) -> np.ndarray:
    """Return per sector the range of the nearest sample off the body that is not known free."""
    m = RAYS_PER_SECTOR
    fractions = (np.arange(m) + 0.5) / m
    bearings = layout.angle_min + (np.arange(layout.num_sectors)[:, None] + fractions) * (
        layout.increment
    )  # (sectors, m)
    radii = np.arange(step, layout.range_max + 1e-9, step)
    ux, uy = np.cos(bearings).ravel(), np.sin(bearings).ravel()
    xy = np.stack((ux[:, None] * radii, uy[:, None] * radii), axis=-1).reshape(-1, 2)
    off_body = ~np.asarray((body.contains if isinstance(body, Footprint) else body)(xy), bool)
    hidden = np.zeros(len(xy), dtype=bool)
    hidden[off_body] = ~np.asarray(known_free(xy[off_body]), dtype=bool)
    hidden = hidden.reshape(len(ux), len(radii))
    first = np.where(hidden.any(axis=1), radii[np.argmax(hidden, axis=1)], np.inf)
    nearest = first.reshape(layout.num_sectors, m).min(axis=1)
    ranges = np.minimum(nearest, layout.range_max).astype(np.float32)
    if contact is not None and len(contact) >= k:  # k band returns in a sector: possibly touching
        ranges = np.minimum(ranges, kth_ranges(layout, contact, k))
    return ranges
