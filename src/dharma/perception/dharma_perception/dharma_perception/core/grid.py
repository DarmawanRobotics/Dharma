"""Visibility-aware memory on a rolling odom grid: when cells were observed, unseen obstacles."""

from __future__ import annotations

import math
from typing import Callable

import numpy as np

from dharma_utils.math import Pose2D

NEVER = -math.inf


class VisibilityGrid:
    """Odom grid around the robot: last observed time per cell, obstacles kept while unseen."""

    def __init__(self, size: float, resolution: float, memory_sec: float, memory_distance: float):
        self.resolution = resolution
        self.n = max(2, math.ceil(size / resolution))
        self.memory_sec = memory_sec
        self.memory_distance = memory_distance
        self.origin: np.ndarray | None = None  # odom xy of the corner of cell [0, 0]
        self.seen_at = np.full((self.n, self.n), NEVER)
        self.obstacle_at = np.full((self.n, self.n), NEVER)
        self.obstacle_odo = np.zeros((self.n, self.n))
        self.travelled = 0.0
        self._pose: Pose2D | None = None
        self._visible = np.zeros((self.n, self.n), dtype=bool)

    def clear(self):
        """Forget everything (no odometry, a jump or a replay)."""
        self.origin = self._pose = None
        self.seen_at.fill(NEVER)
        self.obstacle_at.fill(NEVER)
        self._visible.fill(False)

    def update(
        self,
        odom_base: Pose2D,
        stamp: float,
        visible: Callable[[np.ndarray], np.ndarray],
        obstacles: np.ndarray,
    ):
        """Record one cloud: cells visible(xy base) now are observed; obstacles (base xy) kept."""
        if self._pose is not None:
            step = self._pose.between(odom_base)
            self.travelled += math.hypot(step.x, step.y)
        self._pose = odom_base
        self._follow(odom_base)
        centres = odom_base.inverse().apply(self._centres())
        self._visible = np.asarray(visible(centres), dtype=bool).reshape(self.n, self.n)
        self.seen_at[self._visible] = stamp
        self.obstacle_at[self._visible] = NEVER  # seen again: what is there now comes back below
        rows, cols = self._cells(
            odom_base.apply(np.asarray(obstacles, dtype=float).reshape(-1, 2))
        )
        self.obstacle_at[rows, cols] = stamp
        self.obstacle_odo[rows, cols] = self.travelled
        stale = self.obstacle_at < stamp - self.memory_sec
        if self.memory_distance > 0.0:
            stale |= self.travelled - self.obstacle_odo > self.memory_distance
        self.obstacle_at[stale | (self.obstacle_at > stamp + 1.0)] = NEVER

    def remembered(self, odom_base: Pose2D) -> np.ndarray:
        """Return the obstacle cells no head sees now, as base_link xy cell centres."""
        kept = np.isfinite(self.obstacle_at) & ~self._visible
        if self.origin is None or not kept.any():
            return np.empty((0, 2))
        return odom_base.inverse().apply(self._centres()[kept.ravel()])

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

    def _centres(self) -> np.ndarray:
        """Return the odom xy of every cell centre, row-major ([row = y, column = x])."""
        c = (np.arange(self.n) + 0.5) * self.resolution
        gx, gy = np.meshgrid(self.origin[0] + c, self.origin[1] + c)
        return np.column_stack((gx.ravel(), gy.ravel()))

    def _cells(self, odom_xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return the (row, column) of the odom points inside the grid."""
        idx = np.floor((odom_xy - self.origin) / self.resolution).astype(np.int64)
        idx = idx[np.all((idx >= 0) & (idx < self.n), axis=1)]
        return idx[:, 1], idx[:, 0]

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
        self.obstacle_odo[:] = _shifted(self.obstacle_odo, shift, 0.0)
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
