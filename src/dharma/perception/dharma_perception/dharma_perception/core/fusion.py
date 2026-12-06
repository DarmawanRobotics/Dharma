"""Merge the filtered sets of several sensors: one point set, one timeline (pure, no ROS)."""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.stage import Filtered
from dharma_utils.math import Pose2D
from dharma_utils.robot import RobotProfile

REWIND_SEC = 1.0  # several sensors: a stamp further back than this is a clock rewind


def newest(sets: Sequence[Filtered]) -> Filtered:
    """Return the set with the newest stamp (the first of equal ones)."""
    return max(sets, key=lambda s: s.stamp)


def unite(sets: Sequence[Filtered]) -> Obstacles:
    """Return the obstacle points of every set in the newest set's base frame."""
    if len(sets) == 1:
        return sets[0].obstacles
    if any(s.odom_base is None for s in sets):
        raise ValueError('every set needs an odom pose to be moved to the newest one')
    last = newest(sets)
    xy, height = [np.empty((0, 2))], [np.empty(0)]
    for s in sets:
        points = s.obstacles.xy
        if s is not last:
            points = last.odom_base.inverse().apply(s.odom_base.apply(points))  # through odom
        xy.append(np.asarray(points, dtype=float).reshape(-1, 2))
        height.append(np.asarray(s.obstacles.height, dtype=float).reshape(-1))
    return Obstacles(np.vstack(xy), np.concatenate(height))


def unmergeable(sets: Sequence[Filtered], max_age: float) -> str:
    """Return why several sets cannot be merged (no odom pose, too old); empty: they can."""
    if len(sets) < 2:
        return ''
    if any(s.odom_base is None for s in sets):
        return 'a cloud has no odom pose (odom -> base TF): its points cannot be moved'
    stamp = newest(sets).stamp
    age = max(stamp - s.stamp for s in sets)
    if age > max_age:
        return f'a cloud is {age:.2f} s older than the newest (input.timeout_sec {max_age:g} s)'
    return ''


class Timeline:
    """One monotone clock for the memories across interleaved sensors; finds odometry jumps."""

    def __init__(self, robot: RobotProfile, max_jump: float):
        self.robot = robot
        self.max_jump = max_jump
        self.pose: Pose2D | None = None
        self.stamp: float | None = None

    def reset(self):
        """Forget the last pose (no odometry)."""
        self.pose = self.stamp = None

    def advance(self, pose: Pose2D, stamp: float, rewind: float = 0.0) -> tuple[float, bool]:
        """Return the memory time at stamp and True to clear the memories (older than rewind)."""
        if self.pose is None or self.stamp is None:
            self.pose, self.stamp = pose, stamp
            return stamp, False
        dt = stamp - self.stamp
        jumped = dt < -rewind or self._jumped(pose, abs(dt))
        if dt >= 0.0 or jumped:  # an older set within rewind leaves the clock where it is
            self.pose, self.stamp = pose, stamp
        return self.stamp, jumped

    def _jumped(self, pose: Pose2D, dt: float) -> bool:
        """Return True when odom moved faster than the robot can (odometry reset or jump)."""
        limits = self.robot.limits
        speed = max(limits.max_vx, limits.max_vy)
        reach = 2.0 * speed * dt + self.max_jump
        turn = 2.0 * limits.max_wz * dt + math.radians(30.0)
        delta = self.pose.between(pose)
        return math.hypot(delta.x, delta.y) > reach or abs(delta.yaw) > turn
