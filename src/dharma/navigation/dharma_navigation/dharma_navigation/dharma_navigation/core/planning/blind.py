"""Whether a path starts into directions the safety scan has no data for (AUTO, partial)."""

from __future__ import annotations

import math

import numpy as np

from dharma_utils.math import Pose2D, angle_diff
from dharma_utils.robot import Footprint

STEP_M = 0.02  # between the poses checked along the path
STEP_YAW = math.radians(2.0)  # between the poses checked while turning


def start_poses(start: Pose2D, waypoints, length: float) -> list[Pose2D]:
    """Return poses from start along the waypoints until length (m) is covered, turns included."""
    poses, travelled, prev = [], 0.0, start
    for w in waypoints:
        dx, dy = float(w.x) - prev.x, float(w.y) - prev.y
        turn = angle_diff(float(w.yaw), prev.yaw)
        distance = math.hypot(dx, dy)
        n = max(1, math.ceil(distance / STEP_M), math.ceil(abs(turn) / STEP_YAW))
        poses += [
            Pose2D(prev.x + f * dx, prev.y + f * dy, prev.yaw + f * turn)
            for f in np.arange(1, n + 1) / n
        ]
        travelled += distance
        if travelled >= length:
            break
        prev = Pose2D(float(w.x), float(w.y), float(w.yaw))
    return poses


def starts_unseen(
    footprint: Footprint, start: Pose2D, waypoints, unseen: np.ndarray, length: float
) -> bool:
    """Return True when the body, over the first length (m) of the path, covers an unseen point."""
    if len(unseen) == 0:
        return False
    back = start.inverse()
    for pose in start_poses(start, waypoints, length):
        local = (back @ pose).inverse().apply(unseen)
        if np.any(footprint.contains(local)):
            return True
    return False
