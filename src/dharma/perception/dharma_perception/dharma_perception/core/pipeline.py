"""From one cloud (and a depth camera's) to the front and safety sector ranges (pure, no ROS)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from dharma_perception.core.blindness import check_blind
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.depth import DepthCloud
from dharma_perception.core.filtering import Obstacles, obstacle_points, self_mask
from dharma_perception.core.livox import noise_mask
from dharma_perception.core.memory import NearField, ObstacleMemory
from dharma_perception.core.sectors import SectorLayout, kth_ranges
from dharma_utils.math import Pose2D, transform_points
from dharma_utils.robot import RobotProfile


@dataclass(frozen=True)
class Frame:
    """One cloud and what is known about the robot when it was taken."""

    xyz: np.ndarray
    sensor_to_base: np.ndarray
    stamp: float
    tags: np.ndarray | None = None
    tilt: np.ndarray | None = None
    odom_base: Pose2D | None = None


@dataclass(frozen=True)
class ScanResult:
    """
    Ranges of both scans, the obstacle points and why the scans are BLOCKED (if they are).

    depth: the safety sector ranges of the depth camera alone (empty: no depth cloud merged).
    """

    front: np.ndarray
    safety: np.ndarray
    obstacles: Obstacles
    remembered: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    blocked_reason: str = ''
    depth: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=np.float32))


class SectorPipeline:
    """
    Noise and self filter, blindness, leveling, band, k-th binning and obstacle memory.

    A usable depth cloud (core.depth) joins both scans and the memory: its points passed their
    own filters, so one point makes a sector's range (k = 1). With depth.required, a missing or
    unusable one BLOCKS every sector; otherwise the scans come from the LiDAR alone.
    """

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
        self._last_pose: Pose2D | None = None
        self._last_stamp: float | None = None
        noise = config.filter
        self._noise_fields = tuple(
            name
            for name, on in (
                ('adhesion', noise.drop_adhesion_noise),
                ('particle', noise.drop_particle_noise),
                ('other', noise.drop_other_noise),
            )
            if on
        )

    def blocked(self, reason: str) -> ScanResult:
        """Both scans with every sector BLOCKED (blind, no TF, no data)."""
        return ScanResult(
            self.front.blocked(), self.safety.blocked(), Obstacles.empty(), blocked_reason=reason
        )

    def process(self, frame: Frame, depth: DepthCloud | None = None) -> ScanResult:
        """Return the scans of one cloud; BLOCKED when the cloud or the leveling is unusable."""
        xyz = np.asarray(frame.xyz, dtype=float).reshape(-1, 3)
        if frame.tags is not None and self._noise_fields:
            xyz = xyz[~noise_mask(frame.tags, self._noise_fields, self.config.filter.noise_level)]
        base = transform_points(frame.sensor_to_base, xyz)
        on_robot = self_mask(base, self.robot.footprint, self.config.filter.self_margin)
        b = self.config.blind
        blind = check_blind(xyz[~on_robot], b.min_points, b.regions, b.min_region_points)
        if blind.blind:
            return self.blocked(f'LiDAR blind: {blind.reason}')
        if self.config.filter.level_source == 'tf' and frame.tilt is None:
            return self.blocked('no roll/pitch of the base (odom -> base TF)')
        d = self.config.depth
        if d.enabled and d.required and (depth is None or depth.reason):
            return self.blocked(f'depth camera: {"no cloud" if depth is None else depth.reason}')
        obstacles = obstacle_points(
            base[~on_robot], self.robot.footprint, self.robot.base_height,
            self.config.filter, frame.tilt,
        )  # fmt: skip
        front = kth_ranges(self.front, obstacles.xy, self.config.front.k)
        safety, confirmed = self._safety(obstacles)
        camera = np.empty(0, dtype=np.float32)
        if depth is not None and not depth.reason:
            seen = depth.obstacles
            front = np.minimum(front, kth_ranges(self.front, seen.xy, 1))
            camera = kth_ranges(self.safety, seen.xy, 1)
            safety = np.minimum(safety, camera)
            confirmed = Obstacles(
                np.vstack((confirmed.xy, seen.xy)), np.concatenate((confirmed.height, seen.height))
            )
        remembered = self._remember(frame, confirmed)
        if len(remembered):
            safety = np.minimum(safety, kth_ranges(self.safety, remembered, 1))
        return ScanResult(front, safety, obstacles, remembered, depth=camera)

    def _safety(self, obstacles: Obstacles) -> tuple[np.ndarray, Obstacles]:
        """Return the safety ranges and the obstacle points in sectors confirmed by k points."""
        k = self.config.safety.k
        rows, idx, _ = self.safety.locate(obstacles.xy)
        counts = np.bincount(idx, minlength=self.safety.num_sectors)
        keep = rows[counts[idx] >= k]
        confirmed = Obstacles(obstacles.xy[keep], obstacles.height[keep])
        return kth_ranges(self.safety, obstacles.xy, k), confirmed

    def _remember(self, frame: Frame, confirmed: Obstacles) -> np.ndarray:
        """Update the memory with the confirmed points; return the hidden remembered points."""
        m = self.config.memory
        if not (m.enabled and self.config.safety.enabled) or frame.odom_base is None:
            self.memory.clear()
            self._last_pose = None
            return np.empty((0, 2))
        if self._jumped(frame.odom_base, frame.stamp):
            self.memory.clear()
        self._last_pose, self._last_stamp = frame.odom_base, frame.stamp
        self.memory.update(frame.odom_base, confirmed.xy, confirmed.height, frame.stamp)
        return self.memory.hidden(frame.odom_base, frame.stamp, self.view(frame.sensor_to_base))

    def view(self, sensor_to_base: np.ndarray) -> NearField:
        """Return what the lowest beam of the sensor sees from its mount."""
        return NearField.of_mount(
            sensor_to_base, self.robot.base_height, math.radians(self.config.memory.lower_fov_deg)
        )

    def _jumped(self, pose: Pose2D, stamp: float) -> bool:
        """Return True when odom moved faster than the robot can (odometry reset or jump)."""
        if self._last_pose is None or self._last_stamp is None:
            return False
        dt = stamp - self._last_stamp
        if dt < 0.0:
            return True
        limits = self.robot.limits
        speed = max(limits.max_vx, limits.max_vy)
        reach = 2.0 * speed * dt + self.config.memory.max_jump
        turn = 2.0 * limits.max_wz * dt + math.radians(30.0)
        delta = self._last_pose.between(pose)
        return math.hypot(delta.x, delta.y) > reach or abs(delta.yaw) > turn
