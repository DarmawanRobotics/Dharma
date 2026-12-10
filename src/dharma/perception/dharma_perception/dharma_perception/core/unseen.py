"""Per sector, the distance where space stops being known free (perception/safety_unseen)."""

from __future__ import annotations

import math
from typing import Callable, Union

import numpy as np

from dharma_perception.core.sectors import SectorLayout, kth_ranges
from dharma_utils.robot import Footprint

OnRobot = Union[Footprint, Callable[[np.ndarray], np.ndarray]]
Test = Callable[[np.ndarray], np.ndarray]

RAYS_PER_SECTOR = 3  # bearings sampled across each sector: its edges are as near as its centre


class UnseenRays:
    """The samples along every sector's rays, those on the robot left out once for all."""

    def __init__(self, layout: SectorLayout, body: OnRobot, step: float):
        m = RAYS_PER_SECTOR
        fractions = (np.arange(m) + 0.5) / m
        bearings = layout.angle_min + (np.arange(layout.num_sectors)[:, None] + fractions) * (
            layout.increment
        )  # (sectors, m)
        self.layout = layout
        self.radii = np.arange(step, layout.range_max + 1e-9, step)
        ux, uy = np.cos(bearings).ravel(), np.sin(bearings).ravel()
        self.rays = len(ux)
        xy = np.stack((ux[:, None] * self.radii, uy[:, None] * self.radii), axis=-1)
        xy = xy.reshape(-1, 2)
        on = np.asarray((body.contains if isinstance(body, Footprint) else body)(xy), bool)
        self.off = np.flatnonzero(~on)  # the samples off the robot
        self.xy = xy
        self._key: object = None
        self._unseen = np.zeros(len(xy), dtype=bool)
        self._by_range = np.empty(0, dtype=np.int64)  # the unseen samples, nearest first
        self._ranges = np.empty(0)

    def ranges(
        self,
        seen: Test,
        key: object = None,
        recent: Test | None = None,
        reach: float = math.inf,
        contact: np.ndarray | None = None,
        k: int = 1,
    ) -> np.ndarray:
        """Return the ranges: unseen unless seen(xy), or recent(xy) within reach; seen by key."""
        if key is None or key != self._key:  # seen depends on key alone (the live heads)
            self._unseen[:] = False
            self._unseen[self.off] = ~np.asarray(seen(self.xy[self.off]), dtype=bool)
            rows = np.flatnonzero(self._unseen)
            r = np.tile(self.radii, self.rays)[rows]
            order = np.argsort(r, kind='stable')
            self._by_range, self._ranges = rows[order], r[order]
            self._key = key
        hidden = self._unseen
        if recent is not None:  # only unseen samples within reach can be known free by it
            hidden = hidden.copy()
            rows = self._by_range[: np.searchsorted(self._ranges, reach, side='right')]
            hidden[rows[np.asarray(recent(self.xy[rows]), dtype=bool)]] = False
        return self._first(hidden.reshape(self.rays, len(self.radii)), contact, k)

    def _first(self, hidden: np.ndarray, contact: np.ndarray | None, k: int) -> np.ndarray:
        """Return per sector the range of its nearest hidden sample, or a contact's."""
        layout = self.layout
        first = np.where(hidden.any(axis=1), self.radii[np.argmax(hidden, axis=1)], np.inf)
        nearest = first.reshape(layout.num_sectors, RAYS_PER_SECTOR).min(axis=1)
        ranges = np.minimum(nearest, layout.range_max).astype(np.float32)
        if contact is not None and len(contact) >= k:  # k band returns: possibly touching
            ranges = np.minimum(ranges, kth_ranges(layout, contact, k))
        return ranges


def unseen_ranges(
    layout: SectorLayout,
    known_free: Test,
    body: OnRobot,
    step: float,
    contact: np.ndarray | None = None,
    k: int = 1,
) -> np.ndarray:
    """Return per sector the range of the nearest sample off the body that is not known free."""
    return UnseenRays(layout, body, step).ranges(known_free, None, None, math.inf, contact, k)
