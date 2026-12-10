"""From one LiDAR cloud (and a depth camera's) to the front and safety sector ranges (pure)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from dharma_perception.core.cluster import dense
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.depth import DepthCloud
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.floor import Floor
from dharma_perception.core.memory import ObstacleMemory
from dharma_perception.core.moving import moving_ranges
from dharma_perception.core.sectors import (
    BLOCKED,
    SectorLayout,
    kth_ranges,
    kth_ranges_located,
    polar_of,
)
from dharma_perception.core.seeing import Seeing
from dharma_perception.core.stage import Filtered, Frame, filter_cloud
from dharma_perception.core.timeline import Timeline
from dharma_utils.robot import RobotProfile

__all__ = ['Filtered', 'Frame', 'ScanResult', 'SectorPipeline']


@dataclass(frozen=True)
class ScanResult:
    """Both scans' ranges, the obstacle points, why BLOCKED, the depth camera's ranges."""

    front: np.ndarray
    safety: np.ndarray
    obstacles: Obstacles
    remembered: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    blocked_reason: str = ''
    depth: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=np.float32))
    unseen: np.ndarray | None = None  # perception/safety_unseen ranges; None: visibility off
    floor: Floor | None = None  # the LiDAR floor fit (None: filter.floor_fit off or BLOCKED)
    moving: np.ndarray | None = None  # perception/safety_moving ranges; None: moving.* off


class SectorPipeline:
    """LiDAR and depth camera to sector scans: filters, blindness, band, binning, memories."""

    def __init__(self, config: PerceptionConfig, robot: RobotProfile):
        self.config = config
        self.robot = robot
        f, s = config.front, config.safety
        self.front = SectorLayout.front(
            math.radians(f.fov_deg), f.num_sectors, f.range_min, f.range_max
        )
        self.safety = SectorLayout.circle(s.num_sectors, s.range_min, s.range_max)
        m = config.memory
        self.memory = ObstacleMemory(m.memory_sec, m.radius, m.resolution, m.max_cells)
        seconds = config.depth.memory_sec
        self.depth_memory = ObstacleMemory(seconds, m.radius, m.resolution, m.max_cells)
        self.timeline = Timeline(robot, m.max_jump)
        self.seeing = Seeing(config, robot, self.safety) if config.visibility.enabled else None

    def blocked(self, reason: str) -> ScanResult:
        """Both scans with every sector BLOCKED (blind, no TF, no data); the grid is kept."""
        # One bad cloud (a TF hiccup) must not forget an obstacle beside the body: the grid is
        # cleared only on a loss of continuity (Seeing.step: no pose, a jump, a long gap).
        unseen = None
        if self.seeing is not None:
            unseen = self.safety.blocked()  # the input is invalid: consumers read all unseen
        moving = self.safety.blocked() if self.config.moving.enabled else None
        return ScanResult(
            self.front.blocked(),
            self.safety.blocked(),
            Obstacles.empty(),
            blocked_reason=reason,
            unseen=unseen,
            moving=moving,
        )

    def process(self, frame: Frame, depth: DepthCloud | None = None) -> ScanResult:
        """Return the scans of one cloud; BLOCKED when the cloud or the leveling is unusable."""
        cloud = self.filter(frame)
        if cloud.reason:
            return self.blocked(cloud.reason)
        d = self.config.depth
        if d.enabled and d.required and (depth is None or depth.reason):
            return self.blocked(f'depth camera: {"no cloud" if depth is None else depth.reason}')
        obstacles = cloud.obstacles
        c = self.config.cluster  # a few points alone: noise, kept by the grid if not dropped here
        keep = dense(obstacles.xy, c.cell, c.min_points, c.reach)
        if not keep.all():
            obstacles = Obstacles(obstacles.xy[keep], obstacles.height[keep])
        polar = polar_of(obstacles.xy)  # once for both layouts
        front = kth_ranges(self.front, obstacles.xy, self.config.front.k, polar)
        safety, confirmed, located = self._safety(obstacles, polar)
        live = safety  # the LiDAR points' ranges alone
        camera = np.empty(0, dtype=np.float32)
        if depth is not None and not depth.reason:
            seen = depth.obstacles.xy
            front = np.minimum(front, kth_ranges(self.front, seen, 1))
            camera = kth_ranges(self.safety, seen, 1)
            safety = np.minimum(safety, camera)
        remembered = self._remember(cloud, confirmed, depth)
        still = np.zeros(len(remembered), dtype=bool)  # the memories' points: never static
        unseen = None
        if self.seeing is not None:
            kept, unseen = self.seeing.step(cloud, confirmed)
            front = np.minimum(front, kth_ranges(self.front, kept, 1))
            remembered = np.vstack((remembered, kept))
            still = np.concatenate((still, self.seeing.kept_static))
        if len(remembered):
            safety = np.minimum(safety, kth_ranges(self.safety, remembered, 1))
        moving = None
        if self.config.moving.enabled:
            moving = self._moving(obstacles, located, live, remembered[~still])
            if len(camera):  # the depth camera's: never static
                moving = np.minimum(moving, camera)
        if cloud.coverage is not None:  # a 2D scan: free no farther than seen, unseen BLOCKED
            front = _covered(front, cloud.coverage, self.front)
            safety = _covered(safety, cloud.coverage, self.safety)
            if moving is not None:
                moving = _covered(moving, cloud.coverage, self.safety)
        if moving is not None:
            moving = moving_ranges(safety, moving)
        return ScanResult(
            front,
            safety,
            obstacles,
            remembered,
            depth=camera,
            unseen=unseen,
            floor=cloud.floor,
            moving=moving,
        )

    def filter(self, frame: Frame) -> Filtered:
        """Return the obstacle points of one cloud, or why it blocks the scans."""
        return filter_cloud(self.config, self.robot, frame)

    def _safety(self, obstacles: Obstacles, polar=None):
        """Return the safety ranges, the points in sectors confirmed by k, and the locate."""
        k = self.config.safety.k
        rows, idx, r = self.safety.locate(obstacles.xy, polar)
        counts = np.bincount(idx, minlength=self.safety.num_sectors)
        keep = rows[counts[idx] >= k]
        confirmed = Obstacles(obstacles.xy[keep], obstacles.height[keep])
        ranges = kth_ranges_located(self.safety, idx, r, k)  # one locate for both
        return ranges, confirmed, (rows, idx, r)

    def _moving(self, obstacles: Obstacles, located, live, remembered) -> np.ndarray:
        """Return the safety ranges of the LiDAR and remembered obstacles that are not static."""
        rows, idx, r = located
        moving = live.copy()  # a sector without a static point keeps its live range
        if self.seeing is not None:  # else no grid: nothing static
            on = np.flatnonzero(r <= self.seeing.reach)  # off the grid: moving
            still = on[self.seeing.static(obstacles.xy[rows[on]])]
            if len(still):  # the sectors with a static point: the k-th of the others
                held = np.zeros(self.safety.num_sectors, dtype=bool)
                held[idx[still]] = True
                loose = held[idx]
                loose[still] = False
                k = self.config.safety.k
                moving[held] = kth_ranges_located(self.safety, idx[loose], r[loose], k)[held]
        if len(remembered):
            moving = np.minimum(moving, kth_ranges(self.safety, remembered, 1))
        return moving

    def _remember(
        self, cloud: Filtered, confirmed: Obstacles, depth: DepthCloud | None
    ) -> np.ndarray:
        """Update both memories; return the remembered points to merge into the safety scan."""
        odom = cloud.odom_base
        lidar = self.config.memory.enabled and self.seeing is None  # else the grid remembers
        camera = self.config.depth.enabled and self.config.depth.memory_sec > 0.0
        if odom is None or not self.config.safety.enabled or not (lidar or camera):
            self.memory.clear()
            self.depth_memory.clear()
            self.timeline.reset()
            return np.empty((0, 2))
        stamp, jumped = self.timeline.advance(odom, cloud.stamp)
        if jumped:
            self.memory.clear()
            self.depth_memory.clear()
        out = [np.empty((0, 2))]
        if lidar:
            self.memory.update(odom, confirmed.xy, confirmed.height, stamp)
            out.append(self.memory.hidden(odom, stamp, cloud.view))
        if camera:
            seeing = depth.view if depth is not None and not depth.reason else None
            if seeing is not None:
                self.depth_memory.forget(odom, seeing.contains)  # it sees there now
            if depth is not None and not depth.reason:
                self.depth_memory.update(odom, depth.obstacles.xy, depth.obstacles.height, stamp)
            hidden = self.depth_memory.hidden(odom, stamp, cloud.view)
            out.append(hidden if seeing is None else hidden[~seeing.contains(hidden)])
        return np.vstack(out)


def _covered(ranges: np.ndarray, coverage, layout: SectorLayout) -> np.ndarray:
    """Return the ranges of a 2D scan: free no farther than it reaches, its unseen BLOCKED."""
    ranges = np.minimum(ranges, coverage.reach(layout).astype(np.float32))
    ranges[coverage.unseen(layout)] = BLOCKED
    return ranges
