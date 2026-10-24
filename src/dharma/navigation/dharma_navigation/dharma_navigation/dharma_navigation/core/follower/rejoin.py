"""
Where to walk back onto the route after backing up, and whether to turn in place first.

The candidates are the route points from the first one past the stop on, while they are within
reach of the robot. A point is reachable when its straight approach is clear from where the
robot stands: an omni robot more than turn_yaw off the point's heading turns in place onto it
first (when the turn has room) and then walks straight to the point at that heading; otherwise
it walks there directly, which must be clear at its heading and at the point's. A differential
robot turns toward the point and drives (forward or backward, as the final approach does).
Clear: the footprint swept along the way (core.sweep, the guard's point model) reaches the
point with the room the guard still needs there to move at the approach's slowest speed. The
first reachable point wins; with none, the plan names the first point and how far its way is
free, so the follower reports BLOCKED with the reason.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.path.route import Route
from dharma_navigation.core.sweep import swept_clearance
from dharma_utils.math import Pose2D, angle_diff
from dharma_utils.safety import rotation_room

TURN_YAW = math.radians(20.0)  # further off the point's heading: turn in place first (omni)


@dataclass(frozen=True)
class JoinPlan:
    """The route point to walk to, whether to turn first, and the way to it."""

    target: int
    turn_first: bool = False
    reachable: bool = True
    free: float = math.inf
    distance: float = 0.0


@dataclass(frozen=True)
class Way:
    """One way to a point: clear or not, turning first, free distance and length (m)."""

    clear: bool
    turn_first: bool
    free: float
    distance: float


class JoinPlanner:
    """Choose the first route point the robot reaches on a clear straight way."""

    def __init__(self, guard: MotionGuard, min_speed: float, yaw_margin: float, reach: float):
        self.guard = guard
        self.footprint = guard.robot.footprint
        self.can_strafe = guard.robot.can_strafe
        self.min_speed = min_speed
        self.yaw_margin = yaw_margin
        self.reach = reach

    def plan(self, route: Route, first: int, pose: Pose2D, points: np.ndarray) -> JoinPlan:
        """Return the plan from pose with obstacle points (robot frame)."""
        blocked = None
        for i in range(first, len(route)):
            target = route.pose(i)
            if i > first and math.hypot(target.x - pose.x, target.y - pose.y) > self.reach:
                break
            way = self.way(pose, target, points)
            if way.clear:
                return JoinPlan(i, way.turn_first, True, way.free, way.distance)
            blocked = blocked or JoinPlan(first, False, False, way.free, way.distance)
        return blocked or JoinPlan(first)

    def way(self, pose: Pose2D, target: Pose2D, points: np.ndarray) -> Way:
        """Return the way from pose to target (see the module docstring)."""
        local = pose.between(target)
        distance = math.hypot(local.x, local.y)
        if self.can_strafe:
            turn = angle_diff(target.yaw, pose.yaw)
            if abs(turn) > TURN_YAW and self._turn_room(points, turn):
                free = self._free(local, distance, points, turn)
                return Way(self._enough(free, distance), True, free, distance)
            free = min(self._free(local, distance, points, 0.0),
                       self._free(local, distance, points, turn))  # fmt: skip
            return Way(self._enough(free, distance), False, free, distance)
        heading = math.atan2(local.y, local.x) if distance > 1e-6 else 0.0
        if abs(heading) > math.pi / 2.0:
            heading = angle_diff(heading, math.pi)  # backward, as FinalApproach drives
        free = self._free(local, distance, points, heading)
        clear = self._enough(free, distance) and self._turn_room(points, heading)
        return Way(clear, False, free, distance)

    def _free(self, local: Pose2D, distance: float, points: np.ndarray, yaw: float) -> float:
        """Free distance toward local (robot frame) with the body turned by yaw first."""
        if distance < 1e-6:
            return math.inf
        c, s = math.cos(yaw), math.sin(yaw)
        turned = np.asarray(points, dtype=float).reshape(-1, 2) @ np.array([[c, -s], [s, c]])
        ux = (c * local.x + s * local.y) / distance
        uy = (-s * local.x + c * local.y) / distance
        return swept_clearance(self.footprint, ux, uy, turned, self.guard.lateral_margin)

    def _enough(self, free: float, distance: float) -> bool:
        """Return True when the guard still lets the robot move at the slowest speed there."""
        return distance < 1e-6 or self.guard.allowed_speed(free - distance) >= self.min_speed

    def _turn_room(self, points: np.ndarray, turn: float) -> bool:
        if abs(turn) < 1e-6:
            return True
        room = rotation_room(self.footprint, points, turn) - self.yaw_margin
        return room >= abs(turn)
