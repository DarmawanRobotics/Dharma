"""The per-cloud stage: self filter, blindness, leveling and height band of one sensor (pure)."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

import numpy as np

from dharma_perception.core.blindness import check_blind
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.coverage import Coverage, Rays
from dharma_perception.core.filtering import (
    NO_TILT,
    Obstacles,
    band_mask,
    band_points,
    in_band,
    robot_mask,
)
from dharma_perception.core.floor import Floor
from dharma_perception.core.memory import NearField
from dharma_perception.core.noise import in_ghosts
from dharma_utils.math import Pose2D, transform_points
from dharma_utils.robot import RobotProfile


@dataclass(frozen=True)
class Frame:
    """One cloud and what is known about the robot when it was taken."""

    xyz: np.ndarray
    sensor_to_base: np.ndarray
    stamp: float
    tilt: np.ndarray | None = None
    odom_base: Pose2D | None = None
    rays: Rays | None = None  # of a 2D scan: the sectors they miss are BLOCKED; None: all around
    planar: bool = False  # True: a 2D scanner, every point in the sensor's z = 0 plane
    floor_height: float | None = None  # base_link above the floor now (m); None: base_height

    def floor(self, robot: RobotProfile) -> float:
        """Return base_link's height above the floor: the reported one, else the profile's."""
        return robot.base_height if self.floor_height is None else self.floor_height


@dataclass(frozen=True)
class Filtered:
    """Obstacle points of one cloud (level base frame), its stamp, odom pose and lowest view."""

    obstacles: Obstacles
    stamp: float
    odom_base: Pose2D | None
    view: NearField
    reason: str = ''  # why this cloud blocks the scans; empty: usable
    coverage: Coverage | None = None  # the azimuths a 2D scan sees; None: all around
    contact: np.ndarray | None = None  # (N, 2) band returns in the height band (level frame)
    off_body: np.ndarray | None = None  # (N, 3) base_link points off the robot (head liveness)
    floor: Floor | None = None  # the floor fitted near the robot (None: filter.floor_fit off)


def filter_cloud(config: PerceptionConfig, robot: RobotProfile, frame: Frame) -> Filtered:
    """Return the obstacle points of one cloud, or the reason it blocks the scans."""
    view = NearField.of_mount(
        frame.sensor_to_base, frame.floor(robot), math.radians(config.memory.lower_fov_deg)
    )
    unusable = Filtered(Obstacles.empty(), frame.stamp, frame.odom_base, view)
    xyz = np.asarray(frame.xyz, dtype=float).reshape(-1, 3)
    mount = np.asarray(frame.sensor_to_base, dtype=float)
    # a cloud in base_link already (the S10's merged cloud): no transform of 98k points
    base = xyz if np.array_equal(mount, np.eye(4)) else transform_points(mount, xyz)
    on_robot = robot_mask(base, robot, config.filter)
    if config.noise.ghosts:  # a sensor's fixed ghost: no obstacle, like the body
        on_robot |= in_ghosts(base, config.noise.ghosts)
    if frame.planar:
        return _filter_scan(config, robot, frame, base, on_robot, unusable)
    b = config.blind
    off_robot = ~on_robot
    blind = check_blind(xyz, b.min_points, b.regions, b.min_region_points, off_robot)
    if blind.blind:
        return replace(unusable, reason=f'LiDAR blind: {blind.reason}')
    if config.filter.leveled and frame.tilt is None:
        return replace(unusable, reason=NO_TILT)
    off = base[off_robot]  # on_robot: the self filter with the same footprint and bands
    xy, height, keep, floor = band_points(off, frame.floor(robot), config.filter, frame.tilt)
    obstacles = Obstacles(xy[keep], height[keep])
    if not config.visibility.enabled:
        return Filtered(obstacles, frame.stamp, frame.odom_base, view, floor=floor)
    contact = _contact(config, robot, frame, base[on_robot], floor)
    return Filtered(
        obstacles, frame.stamp, frame.odom_base, view, contact=contact, off_body=off, floor=floor
    )


def _contact(config: PerceptionConfig, robot: RobotProfile, frame: Frame, on, floor):
    """Return the level xy of the band returns in the height band (possibly in contact)."""
    if not config.visibility.band_contact:
        return np.empty((0, 2))
    band = on[band_mask(on, robot, config.filter.body_margin)]
    xy, _, keep, _ = band_points(band, frame.floor(robot), config.filter, frame.tilt, floor)
    return xy[keep]


def _filter_scan(
    config: PerceptionConfig,
    robot: RobotProfile,
    frame: Frame,
    base: np.ndarray,
    on_robot: np.ndarray,
    unusable: Filtered,
) -> Filtered:
    """Return the points of a 2D scan; blind with too few rays that give evidence in the band."""
    rays = frame.rays
    if rays is None or int(rays.hit.sum()) != len(base):
        return replace(unusable, reason='LiDAR blind: a scan without rays')
    if not rays.reach > 0.0:  # NaN, 0 or negative: the scanner reports no range it can measure
        return replace(unusable, reason=f'LiDAR blind: range_max {rays.reach} is not positive')
    if config.filter.leveled and frame.tilt is None:
        return replace(unusable, reason=NO_TILT)
    tilt = np.eye(3) if frame.tilt is None else np.asarray(frame.tilt, dtype=float)
    height = float((tilt @ frame.sensor_to_base[:3, 3])[2]) + frame.floor(robot)
    outside = _plane_outside(config, height)
    if outside:
        return replace(unusable, reason=f'LiDAR blind: {outside}')
    off = ~on_robot
    xy, heights, keep = in_band(base[off], frame.floor(robot), config.filter, frame.tilt)
    lost = np.zeros(len(rays.angles), dtype=bool)
    hits = np.flatnonzero(rays.hit)
    lost[hits[on_robot]] = True  # a return on the body: the space behind it is not seen
    lost[hits[off][~keep]] = True  # a return out of the band: floor, above
    lost |= ~rays.hit & _leaves_band(config, frame.sensor_to_base, tilt, height, rays.angles)
    rays = rays.losing(lost)
    evidence = int(rays.seen.sum())  # free rays and points in the band, off the body
    least = config.blind.min_points
    if evidence < least or not rays.seen.any():
        reason = f'{evidence} rays with a range in the height band (min {least})'
        return replace(unusable, reason=f'LiDAR blind: {reason}')
    obstacles = Obstacles(xy[keep], heights[keep])
    coverage = Coverage(rays, frame.sensor_to_base, config.filter.body(robot.footprint), 0.0)
    return Filtered(obstacles, frame.stamp, frame.odom_base, unusable.view, '', coverage)


def _plane_outside(config: PerceptionConfig, height: float) -> str:
    """Return why a scan plane height m above the floor lies outside the height band."""
    f = config.filter
    if f.height_min <= height <= f.height_max:
        return ''
    side = 'filter.height_min' if height < f.height_min else 'filter.height_max'
    return (
        f'scan plane {height:.2f} m above the floor, outside the height band ({side}; '
        f'filter.height_min..height_max {f.height_min:g}..{f.height_max:g} m)'
    )


def _leaves_band(
    config: PerceptionConfig,
    sensor_to_base: np.ndarray,
    tilt: np.ndarray,
    height: float,
    angles: np.ndarray,
) -> np.ndarray:
    """Return True for the rays that leave the height band before safety.range_max."""
    rays = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
    rise = rays @ (tilt @ sensor_to_base[:3, :3]).T[:, 2]
    reach = height + config.safety.range_max * rise
    return (reach < config.filter.height_min) | (reach > config.filter.height_max)
