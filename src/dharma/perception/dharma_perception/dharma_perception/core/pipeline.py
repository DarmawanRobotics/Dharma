"""From the clouds (and a depth camera's) to the front and safety sector ranges (pure, no ROS)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Sequence

import numpy as np

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.depth import DepthCloud
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.fusion import REWIND_SEC, Timeline, newest, unite, unmergeable
from dharma_perception.core.memory import ObstacleMemory
from dharma_perception.core.sectors import BLOCKED, SectorLayout, kth_ranges
from dharma_perception.core.stage import Filtered, Frame, filter_cloud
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

    def blocked(self, reason: str) -> ScanResult:
        """Both scans with every sector BLOCKED (blind, no TF, no data)."""
        return ScanResult(
            self.front.blocked(), self.safety.blocked(), Obstacles.empty(), blocked_reason=reason
        )

    def process(self, frame: Frame, depth: DepthCloud | None = None) -> ScanResult:
        """Return the scans of one cloud; BLOCKED when the cloud or the leveling is unusable."""
        return self.merge([self.filter(frame)], depth)

    def filter(self, frame: Frame) -> Filtered:
        """Return the obstacle points of one cloud, or why it blocks the scans."""
        return filter_cloud(self.config, self.robot, frame)

    def merge(self, sets: Sequence[Filtered], depth: DepthCloud | None = None) -> ScanResult:
        """Return the scans of the filtered sets of several sensors, binned once."""
        if not sets:
            return self.blocked('no cloud')
        reasons = [s.reason for s in sets if s.reason]
        reasons += [r for r in [unmergeable(sets, self.config.input.timeout_sec)] if r]
        if reasons:
            return self.blocked('; '.join(reasons))
        d = self.config.depth
        if d.enabled and d.required and (depth is None or depth.reason):
            return self.blocked(f'depth camera: {"no cloud" if depth is None else depth.reason}')
        obstacles = unite(sets)
        front = kth_ranges(self.front, obstacles.xy, self.config.front.k)
        safety, confirmed = self._safety(obstacles)
        camera = np.empty(0, dtype=np.float32)
        if depth is not None and not depth.reason:
            seen = depth.obstacles.xy
            front = np.minimum(front, kth_ranges(self.front, seen, 1))
            camera = kth_ranges(self.safety, seen, 1)
            safety = np.minimum(safety, camera)
        remembered = self._remember(sets, confirmed, depth)
        if len(remembered):
            safety = np.minimum(safety, kth_ranges(self.safety, remembered, 1))
        front = np.minimum(front, self._reach(sets, self.front))  # free no farther than seen
        safety = np.minimum(safety, self._reach(sets, self.safety))
        front[self._unseen(sets, self.front)] = BLOCKED
        safety[self._unseen(sets, self.safety)] = BLOCKED
        return ScanResult(front, safety, obstacles, remembered, depth=camera)

    @staticmethod
    def _unseen(sets: Sequence[Filtered], layout: SectorLayout) -> np.ndarray:
        """Return True for the sectors no set sees (a set without coverage sees all around)."""
        unseen = np.ones(layout.num_sectors, dtype=bool)
        for s in sets:
            unseen &= s.coverage.unseen(layout) if s.coverage is not None else False
        return unseen

    @staticmethod
    def _reach(sets: Sequence[Filtered], layout: SectorLayout) -> np.ndarray:
        """Return how far each sector is seen: the shortest reach of the 2D scans (inf: none)."""
        reach = np.full(layout.num_sectors, np.inf, dtype=np.float32)
        for s in sets:
            if s.coverage is not None:
                reach = np.minimum(reach, s.coverage.reach(layout).astype(np.float32))
        return reach

    def _safety(self, obstacles: Obstacles) -> tuple[np.ndarray, Obstacles]:
        """Return the safety ranges and the obstacle points in sectors confirmed by k points."""
        k = self.config.safety.k
        rows, idx, _ = self.safety.locate(obstacles.xy)
        counts = np.bincount(idx, minlength=self.safety.num_sectors)
        keep = rows[counts[idx] >= k]
        confirmed = Obstacles(obstacles.xy[keep], obstacles.height[keep])
        return kth_ranges(self.safety, obstacles.xy, k), confirmed

    def _remember(
        self, sets: Sequence[Filtered], confirmed: Obstacles, depth: DepthCloud | None
    ) -> np.ndarray:
        """Update both memories; return the remembered points to merge into the safety scan."""
        last = newest(sets)
        odom = last.odom_base
        lidar = self.config.memory.enabled
        camera = self.config.depth.enabled and self.config.depth.memory_sec > 0.0
        if odom is None or not self.config.safety.enabled or not (lidar or camera):
            self.memory.clear()
            self.depth_memory.clear()
            self.timeline.reset()
            return np.empty((0, 2))
        rewind = REWIND_SEC if len(sets) > 1 else 0.0  # one sensor: any older stamp clears
        stamp, jumped = self.timeline.advance(odom, last.stamp, rewind)
        if jumped:
            self.memory.clear()
            self.depth_memory.clear()
        views = [s.view for s in sets]
        out = [np.empty((0, 2))]
        if lidar:
            self.memory.update(odom, confirmed.xy, confirmed.height, stamp)
            out.append(self.memory.hidden(odom, stamp, views))
        if camera:
            seeing = depth.view if depth is not None and not depth.reason else None
            if seeing is not None:
                self.depth_memory.forget(odom, seeing.contains)  # it sees there now
            if depth is not None and not depth.reason:
                self.depth_memory.update(odom, depth.obstacles.xy, depth.obstacles.height, stamp)
            hidden = self.depth_memory.hidden(odom, stamp, views)
            out.append(hidden if seeing is None else hidden[~seeing.contains(hidden)])
        return np.vstack(out)
