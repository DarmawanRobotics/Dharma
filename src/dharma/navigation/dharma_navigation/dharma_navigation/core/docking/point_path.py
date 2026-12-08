"""Charging-point geometry: errors to the point, the staging pose, the straight legs to it."""

from __future__ import annotations

import math

import numpy as np

from dharma_navigation.core.docking.geometry import DockErrors
from dharma_navigation.core.path.processing import headings, resample
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D, arc_lengths, wrap_angle

PATH_SPACING = 0.1  # m between waypoints, the planner's search.spacing default


def point_errors(robot: Pose2D, point: Pose2D) -> DockErrors:
    """Return the distance to the point, the offset left of its heading line and the yaw error."""
    local = point.between(robot)
    return DockErrors(robot.distance(point), local.y, wrap_angle(robot.yaw - point.yaw))


def staging(point: Pose2D, distance: float) -> Pose2D:
    """Return the pose distance behind the point along its heading, with the point's heading."""
    return point @ Pose2D(-distance, 0.0, 0.0)


def corners(robot: Pose2D, point: Pose2D, staging_distance: float, tolerance: float) -> list:
    """Return the corners of the straight legs: through the staging pose when farther from it."""
    stage = staging(point, staging_distance)
    if staging_distance > 0.0 and robot.distance(point) > staging_distance + tolerance:
        return [(robot.x, robot.y), (stage.x, stage.y), (point.x, point.y)]
    return [(robot.x, robot.y), (point.x, point.y)]


def length(xy: list) -> float:
    """Return the length of a polyline of (x, y) corners."""
    return float(arc_lengths(np.asarray(xy, dtype=float).reshape(-1, 2))[-1])


def legs(xy: list, yaw: float) -> list[RoutePoint]:
    """Return the polyline resampled at PATH_SPACING with headings, the last one set to yaw."""
    dense = resample(np.asarray(xy, dtype=float).reshape(-1, 2), PATH_SPACING)
    if len(dense) < 2:
        raise ValueError('a leg needs two corners')
    yaws = headings(dense)
    route = [RoutePoint(float(x), float(y), float(t)) for (x, y), t in zip(dense, yaws)]
    route[-1] = RoutePoint(route[-1].x, route[-1].y, float(yaw))
    return route


def same_goal(a: Pose2D, b: Pose2D, tolerance: float = 1e-3) -> bool:
    """Return True when two goals are the same pose (within tolerance m and rad)."""
    turn = abs(math.remainder(a.yaw - b.yaw, 2.0 * math.pi))
    return a.distance(b) <= tolerance and turn <= tolerance
