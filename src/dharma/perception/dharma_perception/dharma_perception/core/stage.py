"""The per-cloud stage: self filter, blindness, leveling and height band of one sensor (pure)."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math

import numpy as np

from dharma_perception.core.blindness import check_blind
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.coverage import Coverage
from dharma_perception.core.filtering import Obstacles, obstacle_points, self_mask
from dharma_perception.core.memory import NearField
from dharma_utils.math import Pose2D, transform_points
from dharma_utils.robot import RobotProfile

BLIND_PREFIX = 'LiDAR blind: '  # the reason of a cloud with too few points


@dataclass(frozen=True)
class Frame:
    """One cloud and what is known about the robot when it was taken."""

    xyz: np.ndarray
    sensor_to_base: np.ndarray
    stamp: float
    tilt: np.ndarray | None = None
    odom_base: Pose2D | None = None
    lowest_beam_deg: float | None = None  # of the sensor; None: memory.lower_fov_deg
    fov: tuple[float, float] | None = None  # azimuths seen (rad, sensor frame); None: all


@dataclass(frozen=True)
class Filtered:
    """Obstacle points of one cloud (level base frame), its stamp, odom pose and lowest view."""

    obstacles: Obstacles
    stamp: float
    odom_base: Pose2D | None
    view: NearField
    reason: str = ''  # why this cloud blocks the scans; empty: usable
    coverage: Coverage | None = None  # the azimuths the sensor sees; None: the full circle
    returns: np.ndarray = field(default_factory=lambda: np.empty(0))  # base azimuths (rad)


def filter_cloud(config: PerceptionConfig, robot: RobotProfile, frame: Frame) -> Filtered:
    """Return the obstacle points of one cloud, or the reason it blocks the scans."""
    lowest = (
        config.memory.lower_fov_deg if frame.lowest_beam_deg is None else frame.lowest_beam_deg
    )
    view = NearField.of_mount(frame.sensor_to_base, robot.base_height, math.radians(lowest))
    coverage = None if frame.fov is None else Coverage(*frame.fov, frame.sensor_to_base[:3, :3])
    unusable = Filtered(Obstacles.empty(), frame.stamp, frame.odom_base, view, '', coverage)
    xyz = np.asarray(frame.xyz, dtype=float).reshape(-1, 3)
    base = transform_points(frame.sensor_to_base, xyz)
    on_robot = self_mask(base, robot.footprint, config.filter.self_margin)
    b = config.blind
    blind = check_blind(xyz[~on_robot], b.min_points, b.regions, b.min_region_points)
    if blind.blind:
        return replace(unusable, reason=f'{BLIND_PREFIX}{blind.reason}')
    if config.filter.level_source == 'tf' and frame.tilt is None:
        return replace(unusable, reason='no roll/pitch of the base (odom -> base TF)')
    obstacles = obstacle_points(
        base[~on_robot], robot.footprint, robot.base_height, config.filter, frame.tilt
    )
    returns = np.unique(np.round(np.arctan2(base[~on_robot, 1], base[~on_robot, 0]), 3))
    return Filtered(obstacles, frame.stamp, frame.odom_base, view, '', coverage, returns)
