"""Whether a path starts into directions the safety scan has no data for (AUTO, partial)."""

from __future__ import annotations

import math

import numpy as np

from dharma_navigation.core.config.blind import TURN_MARGIN_M
from dharma_navigation.core.sweep import swept_clearance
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


def arc_pose(command, t: float) -> Pose2D:
    """Return the pose reached after t (s) with the constant twist of command (exact arc)."""
    # the same arc as dharma_control.core.arc.arc_poses, so the guard and the field agree
    theta = command.wz * t
    if abs(command.wz) <= 1e-9:
        return Pose2D(command.vx * t, command.vy * t, 0.0)
    sin, one_minus_cos = math.sin(theta), 1.0 - math.cos(theta)
    x = (command.vx * sin - command.vy * one_minus_cos) / command.wz
    y = (command.vx * one_minus_cos + command.vy * sin) / command.wz
    return Pose2D(x, y, theta)


def leads_into(footprint: Footprint, command, unseen: np.ndarray, distance: float) -> bool:
    """Return True when the body, moving straight along command, enters unseen within distance."""
    speed = math.hypot(command.vx, command.vy)
    ux, uy = command.vx / speed, command.vy / speed
    return swept_clearance(footprint, ux, uy, unseen) <= distance


def covers(footprint: Footprint, local: np.ndarray, heading, turn_margin: float) -> bool:
    """Return True when the body covers an unseen point (body frame) it may not enter."""
    # a point on the side the body translates toward (heading, zero for a turn in place) may not
    # enter it at all; elsewhere a turn may swing the body up to turn_margin (m) into it
    inside = footprint.contains(local)
    if not np.any(inside):
        return False
    leading = local @ np.asarray(heading, dtype=float) > 1e-9
    return bool(np.any(inside & leading) or np.any(footprint.contains(local, -turn_margin)))


def starts_unseen(
    footprint: Footprint,
    start: Pose2D,
    waypoints,
    unseen: np.ndarray,
    length: float,
    turn_margin: float = TURN_MARGIN_M,
) -> bool:
    """Return True when the body, over the first length (m) of the path, enters an unseen point."""
    if len(unseen) == 0:
        return False
    back, prev = start.inverse(), Pose2D(0.0, 0.0, 0.0)
    for pose in start_poses(start, waypoints, length):
        local = back @ pose
        step = local.inverse().apply(np.array([[prev.x, prev.y]]))[0]  # previous pose, body frame
        heading = -step if np.hypot(*step) > 1e-6 else (0.0, 0.0)
        if covers(footprint, local.inverse().apply(unseen), heading, turn_margin):
            return True
        prev = local
    return False
