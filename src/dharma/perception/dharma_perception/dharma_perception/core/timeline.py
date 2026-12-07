"""One monotone clock for the obstacle memories; finds odometry jumps (pure, no ROS)."""

from __future__ import annotations

import math

from dharma_utils.math import Pose2D
from dharma_utils.robot import RobotProfile


class Timeline:
    """The memories' clock: a cloud stamped older than the last one, or an odom jump, clears."""

    def __init__(self, robot: RobotProfile, max_jump: float):
        self.robot = robot
        self.max_jump = max_jump
        self.pose: Pose2D | None = None
        self.stamp: float | None = None

    def reset(self):
        """Forget the last pose (no odometry)."""
        self.pose = self.stamp = None

    def advance(self, pose: Pose2D, stamp: float) -> tuple[float, bool]:
        """Return the memory time at stamp and True to clear the memories (older, or a jump)."""
        if self.pose is None or self.stamp is None:
            self.pose, self.stamp = pose, stamp
            return stamp, False
        dt = stamp - self.stamp
        jumped = dt < 0.0 or self._jumped(pose, dt)
        self.pose, self.stamp = pose, stamp
        return stamp, jumped

    def _jumped(self, pose: Pose2D, dt: float) -> bool:
        """Return True when odom moved faster than the robot can (odometry reset or jump)."""
        limits = self.robot.limits
        speed = max(limits.max_vx, limits.max_vy)
        reach = 2.0 * speed * dt + self.max_jump
        turn = 2.0 * limits.max_wz * dt + math.radians(30.0)
        delta = self.pose.between(pose)
        return math.hypot(delta.x, delta.y) > reach or abs(delta.yaw) > turn
