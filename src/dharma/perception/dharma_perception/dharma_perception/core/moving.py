"""Static or moving per cell of the odom grid: how long its obstacle has stayed in place (pure)."""

from __future__ import annotations

import math

import numpy as np

from dharma_perception.core.config_moving import MovingConfig
from dharma_perception.core.sectors import BLOCKED

NEVER = -math.inf
MAX_STEP = 0.5  # s: a longer gap between clouds counts as this much time in place, no more


class MotionCells:
    """Per grid cell: an obstacle within tolerance without a break, how long, and from where."""

    def __init__(self, n: int, resolution: float, config: MovingConfig, free_sec: float = 0.0):
        self.config = config
        self.free_sec = free_sec  # seen free this long without a break: free (missed returns)
        reach = config.tolerance / resolution + 1e-9
        span = math.floor(reach)
        steps = range(-min(span, n - 1), min(span, n - 1) + 1)
        # the other cells whose centres lie within tolerance (a disk of cells)
        self.offsets = [
            (dr, dc) for dr in steps for dc in steps if 0 < dr * dr + dc * dc <= reach * reach
        ]
        shape = (n, n)
        self.run = np.zeros(shape, dtype=bool)  # an obstacle within tolerance, no break since
        self.age = np.zeros(shape)  # s in place in that run (observed, or seen within tolerance)
        self.appeared = np.zeros(shape, dtype=bool)  # free space was seen there just before
        self.hit = np.zeros(shape, dtype=bool)  # a point seen in the cell since it was free
        self.free_from = np.full(shape, math.inf)  # seen free without a break since
        self.quiet_at = np.full(shape, NEVER)  # last seen free (free_sec without a break)
        self.static = np.zeros(shape, dtype=bool)
        self._stamp: float | None = None

    def clear(self):
        """Forget everything: every obstacle is moving again until it stays in place."""
        self.run.fill(False)
        self.age.fill(0.0)
        self.appeared.fill(False)
        self.hit.fill(False)
        self.free_from.fill(math.inf)
        self.quiet_at.fill(NEVER)
        self.static.fill(False)
        self._stamp = None

    def grids(self) -> list[tuple[np.ndarray, float]]:
        """Return every per-cell array and its empty value (the grid shifts them as it follows)."""
        return [
            (self.run, False),
            (self.age, 0.0),
            (self.appeared, False),
            (self.hit, False),
            (self.free_from, math.inf),
            (self.quiet_at, NEVER),
            (self.static, False),
        ]

    def update(self, stamp: float, observed, live, kept, view=None):
        """Record one cloud: cells observed, with points now, kept by the grid; view: in a FOV."""
        c = self.config
        dt = 0.0 if self._stamp is None else min(max(stamp - self._stamp, 0.0), MAX_STEP)
        self._stamp = stamp
        near = self._dilate(kept | live)  # the grid keeps an obstacle within tolerance
        around = self._dilate(live)  # a point seen within tolerance now
        # Seen free: observed with no point within tolerance, all of that inside the view, for
        # free_sec without a break. Not the grid's obstacle: held (hold_sec) it would keep a
        # person pacing over the same spot from ever being seen gone. At the edge of a field
        # of view a cell's centre is seen and its points may not be: the grid drops them, and
        # an object passed by would come back out of the edge as appeared.
        outside = ~(observed if view is None else view)
        free = observed & ~around & ~self._dilate(outside)
        self.free_from[~free] = math.inf
        self.free_from[free & np.isinf(self.free_from)] = stamp
        quiet = free & (stamp - self.free_from >= self.free_sec - 1e-6)
        self.quiet_at[quiet] = stamp
        self.hit[quiet] = False
        # a break: nothing kept within tolerance any more (gone, or forgotten unseen)
        start = near & ~self.run
        self.run[:] = near
        self.hit[start] = False
        recent = stamp - self.quiet_at <= c.appear_window_sec  # seen free just before the run
        self.appeared[start] = recent[start]
        # A first point in a cell seen free just before: the obstacle moves (a person walking
        # in, a box pushed). Whatever lies within tolerance of it starts over, as appeared: one
        # that stops settles settle_sec from then, not from when it came within tolerance.
        moved = self._dilate(live & ~self.hit & recent) & near | start
        self.hit |= live
        self.age[moved] = 0.0
        self.appeared[moved & ~start] = True
        # time in place counts while observed (held through missed returns: hold_sec) or seen
        # within tolerance; remembered unseen it keeps what it was: nothing settles unseen
        self.age[near & (observed | around) & ~moved] += dt
        needed = np.where(self.appeared, c.settle_sec, c.static_after_sec)
        self.static[:] = near & (self.age >= needed - 1e-6)

    def _dilate(self, mask: np.ndarray) -> np.ndarray:
        """Return True for the cells with a True cell within tolerance."""
        out = mask.copy()
        n = mask.shape[0]
        for dr, dc in self.offsets:
            dst = out[max(dr, 0) : n + min(dr, 0), max(dc, 0) : n + min(dc, 0)]
            dst |= mask[max(-dr, 0) : n + min(-dr, 0), max(-dc, 0) : n + min(-dc, 0)]
        return out


def moving_ranges(safety: np.ndarray, moving: np.ndarray) -> np.ndarray:
    """Return the moving ranges never nearer than safety's, its BLOCKED or NaN sectors copied."""
    safety = np.asarray(safety, dtype=np.float32)
    special = ~(safety > BLOCKED)  # BLOCKED, below, NaN: blocked or unknown, never static
    return np.where(special, safety, np.maximum(np.asarray(moving, np.float32), safety))
