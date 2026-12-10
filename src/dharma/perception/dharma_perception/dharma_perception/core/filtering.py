"""Which LiDAR points are obstacles: self filter, leveling, height band, ground."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_perception.core.floor import Floor, fit_floor
from dharma_utils.math import yaw_of
from dharma_utils.robot import Footprint, RobotProfile

NO_TILT = 'no roll/pitch of the base (odom -> base TF)'
FLOOR_MAX_TILT = math.radians(5.0)  # a fitted floor tilted more than this is not used


def tilt_rotation(odom_base: np.ndarray) -> np.ndarray:
    """Return the roll/pitch part of an odom->base transform (yaw removed), as 3x3."""
    r = np.asarray(odom_base, dtype=float)[:3, :3]
    yaw = yaw_of(r)
    c, s = math.cos(yaw), math.sin(yaw)
    unyaw = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    return unyaw @ r


def level(points: np.ndarray, tilt: np.ndarray | None) -> np.ndarray:
    """Rotate (N, 3) base_link points into the level frame (tilt None: base assumed level)."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    return points if tilt is None else points @ np.asarray(tilt, dtype=float).T


def self_mask(points: np.ndarray, footprint: Footprint, margin: float) -> np.ndarray:
    """Return True for base_link points on the robot (inside the footprint grown by margin)."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    return footprint.contains(points[:, :2], margin)


def robot_mask(points: np.ndarray, robot: RobotProfile, config) -> np.ndarray:
    """Return True for base_link points on the robot: the banded footprint or a body part."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    on = config.body(robot.footprint).contains(points[:, :2])
    if robot.body.boxes:  # box heights above the standing floor, grown for a lower real floor
        on |= robot.body.contains(points, robot.base_height, config.body_margin)
    return on


def band_mask(points: np.ndarray, robot: RobotProfile, margin: float = 0.0) -> np.ndarray:
    """Return True for robot_mask points in the band: off the footprint and off every part."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    off = ~robot.footprint.contains(points[:, :2])
    if robot.body.boxes:
        off &= ~robot.body.contains(points, robot.base_height, margin)
    return off


def ground_offsets(xy: np.ndarray, heights: np.ndarray, cell: float, max_step: float):
    """Return the local floor height under every point (0 where the floor is not seen)."""
    xy = np.asarray(xy, dtype=float).reshape(-1, 2)
    heights = np.asarray(heights, dtype=float).reshape(-1)
    if len(heights) == 0:
        return np.zeros(0)
    keys = np.floor(xy / cell).astype(np.int64)
    _, cell_of = np.unique(keys, axis=0, return_inverse=True)
    cell_of = cell_of.reshape(-1)
    lowest = np.full(cell_of.max() + 1, np.inf)
    np.minimum.at(lowest, cell_of, heights)
    floor = np.where(np.abs(lowest) <= max_step, lowest, 0.0)
    return floor[cell_of]


@dataclass(frozen=True)
class Obstacles:
    """Obstacle points in the level frame: (N, 2) xy and their height above the floor (m)."""

    xy: np.ndarray
    height: np.ndarray

    @staticmethod
    def empty() -> Obstacles:
        """No obstacle points."""
        return Obstacles(np.empty((0, 2)), np.empty(0))


def obstacle_points(
    points: np.ndarray,
    footprint: Footprint,
    base_height: float,
    config,
    tilt: np.ndarray | None,
    masked: bool = False,
) -> Obstacles:
    """Return the points that can block the robot, leveled and within the height band."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if not masked:  # masked: self_mask with this footprint and config's bands already ran
        points = points[~self_mask(points, config.body(footprint), 0.0)]
    xy, height, keep = in_band(points, base_height, config, tilt)
    return Obstacles(xy[keep], height[keep])


def in_band(points: np.ndarray, base_height: float, config, tilt: np.ndarray | None):
    """Return the leveled xy, the height above the floor and the mask of the band's points."""
    xy, height, keep, _ = band_points(points, base_height, config, tilt)
    return xy, height, keep


def band_points(
    points: np.ndarray, base_height: float, config, tilt: np.ndarray | None, floor=None
) -> tuple[np.ndarray, np.ndarray, np.ndarray, Floor | None]:
    """Return in_band's arrays and the floor (given, else fitted; None: floor_fit off)."""
    leveled = level(np.asarray(points, dtype=float).reshape(-1, 3), tilt)
    xy, height = leveled[:, :2], leveled[:, 2] + base_height
    if config.ground_segmentation and len(height):
        height = height - ground_offsets(xy, height, config.ground_cell, config.ground_max_step)
    low = config.height_min
    if config.floor_fit and (len(height) or floor is not None):
        height, low, floor = _on_fitted_floor(xy, height, config, floor)
    keep = (height >= low) & (height <= config.height_max)
    return xy, height, keep, floor


def _on_fitted_floor(xy: np.ndarray, height: np.ndarray, config, floor: Floor | None):
    """Return heights above the floor near the robot, the band bottom per point, the floor."""
    x, y = xy[:, 0], xy[:, 1]
    near = x * x + y * y <= config.floor_fit_radius**2
    if floor is None:
        floor = fit_floor(xy[near], height[near], FLOOR_MAX_TILT, config.floor_max_offset)
    if not floor.fitted:
        return height, config.height_min, floor
    height = height - np.where(near, floor.a * x + floor.b * y + floor.c, 0.0)  # no gathers
    return height, np.where(near, config.near_height_min, config.height_min), floor
