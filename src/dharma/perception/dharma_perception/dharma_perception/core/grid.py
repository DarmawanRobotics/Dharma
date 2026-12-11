"""Visibility-aware memory on a rolling odom grid: when cells were observed, unseen obstacles."""

from __future__ import annotations

import math
from typing import Callable

import numpy as np

from dharma_perception.core.moving import MotionCells
from dharma_utils.math import Pose2D

NEVER = -math.inf
HEIGHT_TOL = 0.05  # m: a height seen this close to an obstacle's band sees the obstacle
MOVING_SPEED = 0.03  # m/s: slower and an unseen obstacle does not age (memory_sec)


class VisibilityGrid:
    """Odom grid around the robot: last observed time per cell, obstacles kept while unseen."""

    def __init__(
        self,
        size: float,
        resolution: float,
        memory_sec: float,
        memory_distance: float,
        heights: tuple[float, ...] = (0.15,),
        standing: float = 0.0,
        hold_sec: float = 0.0,
        clear_sec: float = 0.0,
        still_forget_sec: float = 0.0,
    ):
        self.resolution = resolution
        self.n = max(2, math.ceil(size / resolution))
        self.memory_sec = memory_sec  # 0: no time limit
        self.memory_distance = memory_distance  # 0: no travel limit
        self.heights = np.asarray(heights, dtype=float)
        self.standing = standing  # an obstacle seen this low reaches down to the floor
        self.hold_sec = hold_sec  # an obstacle is kept this long after it was last seen
        self.clear_sec = clear_sec  # and cleared once seen free this long without a break
        # memory_sec counts only moving time: standing still, an unseen obstacle (someone who
        # walked off behind the body, a stray return) would be kept for ever and a refused turn
        # never moves the robot to age it; this forgets it after that long by the clock (0: never)
        self.still_forget_sec = still_forget_sec
        self.origin: np.ndarray | None = None  # odom xy of the corner of cell [0, 0]
        shape = (self.n, self.n)
        self.seen_at = np.full(shape, NEVER)
        self.obstacle_at = np.full(shape, NEVER)
        self.free_since = np.full(shape, math.inf)  # observed without its obstacle since
        self.obstacle_odo = np.zeros(shape)  # travel when last seen
        self.obstacle_age = np.zeros(shape)  # moving time when last seen
        self.low = np.zeros(shape)  # height band of the obstacle seen in the cell
        self.high = np.zeros(shape)
        self.point = np.zeros((self.n, self.n, 2))  # odom xy of its point nearest the robot
        self.travelled = self.moving = 0.0
        self._pose: Pose2D | None = None
        self._stamp: float | None = None
        self._observed = np.zeros(shape, dtype=bool)
        self.motion: MotionCells | None = None  # static or moving per cell (moving.enabled)

    def clear(self):
        """Forget everything (no odometry, a jump, a replay or a long gap)."""
        self.origin = self._pose = self._stamp = None
        self.seen_at.fill(NEVER)
        self.obstacle_at.fill(NEVER)
        self.free_since.fill(math.inf)
        self._observed.fill(False)
        if self.motion is not None:
            self.motion.clear()

    def update(
        self,
        odom_base: Pose2D,
        stamp: float,
        sees: Callable[[np.ndarray], np.ndarray],
        obstacles: np.ndarray,
        heights: np.ndarray | None = None,
        body: Callable[[np.ndarray], np.ndarray] | None = None,
    ):
        """Record one cloud: sees(base xy) per height now; obstacles (base xy, height) kept."""
        self._advance(odom_base, stamp)
        self._follow(odom_base)
        centres = odom_base.inverse().apply(self._centres())
        seen = np.asarray(sees(centres), dtype=bool).reshape(self.n * self.n, -1)
        seen = np.broadcast_to(seen, (len(seen), len(self.heights))).T.reshape(-1, self.n, self.n)
        robot, view = None, seen.any(axis=0)  # view: a head's field of view reaches the cell
        if body is not None:  # the robot and its self-filter band: never an observation
            robot = np.asarray(body(centres), dtype=bool).reshape(self.n, self.n)
            seen = seen & ~robot
        self.seen_at[seen.all(axis=0)] = stamp  # every height seen: known free
        self._clear_seen(self._band_seen(seen), stamp)  # what is there now comes below
        self._insert(odom_base, stamp, obstacles, heights, robot)
        live = self.obstacle_at == stamp  # seen occupied in this cloud
        self._observed = self._band_seen(seen)
        stale = self.obstacle_at > stamp + 1.0
        if self.memory_sec > 0.0:
            stale |= self.moving - self.obstacle_age > self.memory_sec
        if self.memory_distance > 0.0:
            stale |= self.travelled - self.obstacle_odo > self.memory_distance
        if self.still_forget_sec > 0.0:
            stale |= stamp - self.obstacle_at > self.still_forget_sec
        self.obstacle_at[stale] = NEVER
        if self.motion is not None:  # a head sees the cell at some height: observed
            kept = np.isfinite(self.obstacle_at)
            self.motion.update(stamp, seen.any(axis=0), live, kept, view)

    def remembered(self, odom_base: Pose2D) -> np.ndarray:
        """Return the obstacles not seen now: base_link xy of their point nearest the robot."""
        kept = self._kept()
        if self.origin is None or not kept.any():
            return np.empty((0, 2))
        return odom_base.inverse().apply(self.point[kept])

    def remembered_static(self) -> np.ndarray:
        """Return True for the remembered obstacles (in remembered()'s order) that are static."""
        if self.origin is None:
            return np.zeros(0, dtype=bool)
        kept = self._kept()
        if self.motion is None:
            return np.zeros(int(kept.sum()), dtype=bool)
        return self.motion.static[kept]

    def static(self, xy: np.ndarray, odom_base: Pose2D) -> np.ndarray:
        """Return True for (N, 2) base_link points in a cell whose obstacle stayed in place."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        out = np.zeros(len(xy), dtype=bool)
        if self.origin is None or self.motion is None:
            return out  # off the grid, or no grid: moving
        row, col, inside = self._cells(xy, odom_base)
        out[inside] = self.motion.static[row[inside], col[inside]]
        return out

    def recent(self, xy: np.ndarray, odom_base: Pose2D, stamp: float, within: float) -> np.ndarray:
        """Return True for (N, 2) base_link points in a cell observed at most within s ago."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        out = np.zeros(len(xy), dtype=bool)
        if self.origin is None:
            return out
        row, col, inside = self._cells(xy, odom_base)
        out[inside] = stamp - self.seen_at[row[inside], col[inside]] <= within
        return out

    def reach(self, odom_base: Pose2D) -> float:
        """Return the distance from the robot beyond which no point lies on the grid (m)."""
        if self.origin is None:
            return 0.0
        edge = self.n * self.resolution
        corners = self.origin + np.array([[0.0, 0.0], [edge, 0.0], [0.0, edge], [edge, edge]])
        return float(np.hypot(*(corners - [odom_base.x, odom_base.y]).T).max())

    def _kept(self) -> np.ndarray:
        """Return the cells of the obstacles not seen now, or observed without them but held."""
        kept = ~self._observed
        if self._stamp is not None:  # observed without them but held (hold_sec, clear_sec)
            kept |= self.obstacle_at < self._stamp
        return kept & np.isfinite(self.obstacle_at)

    def _cells(self, xy: np.ndarray, odom_base: Pose2D):
        """Return the row, column and on-grid flag of (N, 2) base_link points."""
        odom = odom_base.apply(xy) - self.origin
        col = np.floor(odom[:, 0] / self.resolution).astype(np.int64)
        row = np.floor(odom[:, 1] / self.resolution).astype(np.int64)
        return row, col, (col >= 0) & (col < self.n) & (row >= 0) & (row < self.n)

    def _advance(self, odom_base: Pose2D, stamp: float):
        """Add the travel since the last cloud, and its time when the robot moved."""
        if self._pose is not None and self._stamp is not None:
            step = self._pose.between(odom_base)
            distance, dt = math.hypot(step.x, step.y), stamp - self._stamp
            self.travelled += distance
            if dt > 0.0 and distance >= MOVING_SPEED * dt:
                self.moving += dt
        self._pose, self._stamp = odom_base, stamp

    def _clear_seen(self, observed: np.ndarray, stamp: float):
        """Clear the obstacles of the observed cells: held hold_sec, then clear_sec free."""
        self.free_since[~observed] = math.inf  # unseen: free no longer
        self.free_since[observed & np.isinf(self.free_since)] = stamp
        clear = observed
        if self.hold_sec > 0.0:  # a missed return or a skipped cloud keeps it
            clear = clear & (stamp - self.obstacle_at >= self.hold_sec)
        if self.clear_sec > 0.0:
            clear = clear & (stamp - self.free_since >= self.clear_sec)
        self.obstacle_at[clear] = NEVER

    def _band_seen(self, seen: np.ndarray) -> np.ndarray:
        """Return the cells where a head sees a height within the band of their obstacle."""
        low = np.where(self.low <= self.standing, -math.inf, self.low)[None] - HEIGHT_TOL
        h = self.heights[:, None, None]
        return (seen & (h >= low) & (h <= self.high[None] + HEIGHT_TOL)).any(axis=0)

    def _insert(self, odom_base: Pose2D, stamp: float, obstacles, heights, robot=None):
        """Store the obstacles: per cell the band of heights and the point nearest the robot."""
        base = np.asarray(obstacles, dtype=float).reshape(-1, 2)
        z = np.full(len(base), math.inf) if heights is None else np.asarray(heights, dtype=float)
        lo = np.zeros(len(base)) if heights is None else z  # unknown heights: floor to top
        odom = odom_base.apply(base)
        idx = np.floor((odom - self.origin) / self.resolution).astype(np.int64)
        col, row = idx[:, 0], idx[:, 1]
        inside = np.flatnonzero((col >= 0) & (col < self.n) & (row >= 0) & (row < self.n))
        if robot is not None:  # a cell on the robot is never observed: it takes no obstacle
            inside = inside[~robot[row[inside], col[inside]]]
        if len(inside) == 0:
            return
        # Per cell, not per point (tens of thousands of wall points): one sort by cell, radix
        # for up to 65536 cells, then a reduction per run of equal cells.
        key = row[inside] * self.n + col[inside]
        key = key.astype(np.uint16 if self.n * self.n <= 1 << 16 else np.int64)
        by_cell = np.argsort(key, kind='stable')  # stable: by index within a cell
        order, cell = inside[by_cell], key[by_cell].astype(np.int64)
        starts = np.flatnonzero(np.r_[True, cell[1:] != cell[:-1]])
        rows, cols = np.divmod(cell[starts], self.n)
        near = base[order]
        d = near[:, 0] * near[:, 0] + near[:, 1] * near[:, 1]
        nearest = np.minimum.reduceat(d, starts)
        run = np.repeat(np.arange(len(starts)), np.diff(np.r_[starts, len(cell)]))
        hits = np.flatnonzero(d == nearest[run])  # the nearest; a tie: the first point given
        first = hits[np.r_[True, run[hits][1:] != run[hits][:-1]]]
        low = np.minimum.reduceat(lo[order], starts)
        high = np.maximum.reduceat(z[order], starts)
        kept = np.isfinite(self.obstacle_at[rows, cols])  # else a fresh band
        self.low[rows, cols] = np.where(kept, np.minimum(self.low[rows, cols], low), low)
        self.high[rows, cols] = np.where(kept, np.maximum(self.high[rows, cols], high), high)
        self.point[rows, cols] = odom[order[first]]
        self.obstacle_at[rows, cols] = stamp
        self.free_since[rows, cols] = math.inf  # seen occupied
        self.obstacle_odo[rows, cols] = self.travelled
        self.obstacle_age[rows, cols] = self.moving

    def _centres(self) -> np.ndarray:
        """Return the odom xy of every cell centre, row-major ([row = y, column = x])."""
        c = (np.arange(self.n) + 0.5) * self.resolution
        gx, gy = np.meshgrid(self.origin[0] + c, self.origin[1] + c)
        return np.column_stack((gx.ravel(), gy.ravel()))

    def _follow(self, odom_base: Pose2D):
        """Keep the robot near the grid centre: shift the cells by whole cells when it leaves."""
        half = self.n * self.resolution / 2.0
        target = np.floor((np.array([odom_base.x, odom_base.y]) - half) / self.resolution)
        if self.origin is None:
            self.origin = target * self.resolution
            return
        shift = (target - np.round(self.origin / self.resolution)).astype(int)
        if np.all(np.abs(shift) <= self.n // 4):
            return
        moved = [(self.seen_at, NEVER), (self.obstacle_at, NEVER), (self.free_since, math.inf)]
        if self.motion is not None:
            moved += self.motion.grids()
        for grid, empty in moved:
            grid[:] = _shifted(grid, shift, empty)
        for grid in (self.obstacle_odo, self.obstacle_age, self.low, self.high):
            grid[:] = _shifted(grid, shift, 0.0)
        for axis in range(2):
            self.point[..., axis] = _shifted(self.point[..., axis], shift, 0.0)
        self.origin = target * self.resolution


def _shifted(grid: np.ndarray, shift: np.ndarray, empty: float) -> np.ndarray:
    """Return grid moved by shift (columns, rows) cells towards its origin, the rest empty."""
    out = np.full_like(grid, empty)
    dx, dy = int(shift[0]), int(shift[1])
    n = grid.shape[0]
    if abs(dx) >= n or abs(dy) >= n:
        return out
    src_r = slice(max(dy, 0), n + min(dy, 0))
    dst_r = slice(max(-dy, 0), n + min(-dy, 0))
    src_c = slice(max(dx, 0), n + min(dx, 0))
    dst_c = slice(max(-dx, 0), n + min(-dx, 0))
    out[dst_r, dst_c] = grid[src_r, src_c]
    return out
