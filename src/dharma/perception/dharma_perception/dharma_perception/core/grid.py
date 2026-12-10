"""Visibility-aware memory on a rolling odom grid: when cells were observed, unseen obstacles."""

from __future__ import annotations

import math
from typing import Callable

import numpy as np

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
    ):
        self.resolution = resolution
        self.n = max(2, math.ceil(size / resolution))
        self.memory_sec = memory_sec  # 0: no time limit
        self.memory_distance = memory_distance  # 0: no travel limit
        self.heights = np.asarray(heights, dtype=float)
        self.standing = standing  # an obstacle seen this low reaches down to the floor
        self.origin: np.ndarray | None = None  # odom xy of the corner of cell [0, 0]
        shape = (self.n, self.n)
        self.seen_at = np.full(shape, NEVER)
        self.obstacle_at = np.full(shape, NEVER)
        self.obstacle_odo = np.zeros(shape)  # travel when last seen
        self.obstacle_age = np.zeros(shape)  # moving time when last seen
        self.low = np.zeros(shape)  # height band of the obstacle seen in the cell
        self.high = np.zeros(shape)
        self.point = np.zeros((self.n, self.n, 2))  # odom xy of its point nearest the robot
        self.travelled = self.moving = 0.0
        self._pose: Pose2D | None = None
        self._stamp: float | None = None
        self._observed = np.zeros(shape, dtype=bool)

    def clear(self):
        """Forget everything (no odometry, a jump, a replay or a long gap)."""
        self.origin = self._pose = self._stamp = None
        self.seen_at.fill(NEVER)
        self.obstacle_at.fill(NEVER)
        self._observed.fill(False)

    def update(
        self,
        odom_base: Pose2D,
        stamp: float,
        sees: Callable[[np.ndarray], np.ndarray],
        obstacles: np.ndarray,
        heights: np.ndarray | None = None,
    ):
        """Record one cloud: sees(base xy) per height now; obstacles (base xy, height) kept."""
        self._advance(odom_base, stamp)
        self._follow(odom_base)
        centres = odom_base.inverse().apply(self._centres())
        seen = np.asarray(sees(centres), dtype=bool).reshape(self.n * self.n, -1)
        seen = np.broadcast_to(seen, (len(seen), len(self.heights))).T.reshape(-1, self.n, self.n)
        self.seen_at[seen.all(axis=0)] = stamp  # every height seen: known free
        self.obstacle_at[self._band_seen(seen)] = NEVER  # seen again: what is there comes below
        self._insert(odom_base, stamp, obstacles, heights)
        self._observed = self._band_seen(seen)
        stale = self.obstacle_at > stamp + 1.0
        if self.memory_sec > 0.0:
            stale |= self.moving - self.obstacle_age > self.memory_sec
        if self.memory_distance > 0.0:
            stale |= self.travelled - self.obstacle_odo > self.memory_distance
        self.obstacle_at[stale] = NEVER

    def remembered(self, odom_base: Pose2D) -> np.ndarray:
        """Return the obstacles no head sees now: base_link xy of their point nearest the robot."""
        kept = np.isfinite(self.obstacle_at) & ~self._observed
        if self.origin is None or not kept.any():
            return np.empty((0, 2))
        return odom_base.inverse().apply(self.point[kept])

    def recent(self, xy: np.ndarray, odom_base: Pose2D, stamp: float, within: float) -> np.ndarray:
        """Return True for (N, 2) base_link points in a cell observed at most within s ago."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        out = np.zeros(len(xy), dtype=bool)
        if self.origin is None:
            return out
        idx = np.floor((odom_base.apply(xy) - self.origin) / self.resolution).astype(np.int64)
        inside = np.all((idx >= 0) & (idx < self.n), axis=1)
        out[inside] = stamp - self.seen_at[idx[inside, 1], idx[inside, 0]] <= within
        return out

    def _advance(self, odom_base: Pose2D, stamp: float):
        """Add the travel since the last cloud, and its time when the robot moved."""
        if self._pose is not None and self._stamp is not None:
            step = self._pose.between(odom_base)
            distance, dt = math.hypot(step.x, step.y), stamp - self._stamp
            self.travelled += distance
            if dt > 0.0 and distance >= MOVING_SPEED * dt:
                self.moving += dt
        self._pose, self._stamp = odom_base, stamp

    def _band_seen(self, seen: np.ndarray) -> np.ndarray:
        """Return the cells where a head sees a height within the band of their obstacle."""
        low = np.where(self.low <= self.standing, -math.inf, self.low)[None] - HEIGHT_TOL
        h = self.heights[:, None, None]
        return (seen & (h >= low) & (h <= self.high[None] + HEIGHT_TOL)).any(axis=0)

    def _insert(self, odom_base: Pose2D, stamp: float, obstacles, heights):
        """Store the obstacles: per cell the band of heights and the point nearest the robot."""
        base = np.asarray(obstacles, dtype=float).reshape(-1, 2)
        z = np.full(len(base), math.inf) if heights is None else np.asarray(heights, dtype=float)
        lo = np.zeros(len(base)) if heights is None else z  # unknown heights: floor to top
        odom = odom_base.apply(base)
        idx = np.floor((odom - self.origin) / self.resolution).astype(np.int64)
        inside = np.all((idx >= 0) & (idx < self.n), axis=1)
        order = np.argsort(np.einsum('ij,ij->i', base, base)[inside], kind='stable')
        rows, cols = idx[inside][order, 1], idx[inside][order, 0]
        odom, lo, z = odom[inside][order], lo[inside][order], z[inside][order]
        fresh = ~np.isfinite(self.obstacle_at[rows, cols])
        self.low[rows[fresh], cols[fresh]] = math.inf
        self.high[rows[fresh], cols[fresh]] = -math.inf
        np.minimum.at(self.low, (rows, cols), lo)
        np.maximum.at(self.high, (rows, cols), z)
        _, first = np.unique(rows * self.n + cols, return_index=True)  # nearest point per cell
        self.point[rows[first], cols[first]] = odom[first]
        self.obstacle_at[rows, cols] = stamp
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
        for grid, empty in ((self.seen_at, NEVER), (self.obstacle_at, NEVER)):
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
