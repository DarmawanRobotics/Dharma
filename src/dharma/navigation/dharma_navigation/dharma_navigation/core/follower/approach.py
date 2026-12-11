"""Final approach onto an exact x, y, yaw (stop points, the goal, joining the route)."""

from __future__ import annotations

from dataclasses import dataclass
import math

from dharma_navigation.core.config.follower import ApproachConfig
from dharma_navigation.core.controllers.base import Command
from dharma_utils.math import Pose2D, angle_diff

DIFF_TURN_FIRST = math.radians(20.0)
MIN_YAW_RATE = 0.1


@dataclass(frozen=True)
class ApproachStep:
    """One approach command and how far the robot still is from the target."""

    command: Command
    position_error: float
    yaw_error: float
    done: bool
    turn: float = 0.0  # rad, the turn in place the command starts (0: none)


class FinalApproach:
    """Converge onto a target pose (omni: x, y, yaw together; diff: turn, drive, turn)."""

    def __init__(self, config: ApproachConfig, can_strafe: bool):
        self.config = config
        self.can_strafe = can_strafe
        self.position_reached = False
        self.latched = False  # position_reached kept until the yaw is reached (make room)

    def reset(self):
        """Forget the convergence state before a new target."""
        self.position_reached = self.latched = False

    def step(self, pose: Pose2D, target: Pose2D, turn_last: bool = False) -> ApproachStep:
        """Return the command toward target (turn_last: omni turns only once in position)."""
        cfg = self.config
        local = pose.between(target)
        ex, ey = local.x, local.y
        distance = math.hypot(ex, ey)
        yaw_error = angle_diff(target.yaw, pose.yaw)
        if self.latched and abs(yaw_error) < math.radians(cfg.yaw_tolerance_deg):
            self.latched = False  # turned after making room: back onto the position
        if distance < cfg.position_tolerance:
            self.position_reached = True
        elif distance > 2.0 * cfg.position_tolerance and not self.latched:
            self.position_reached = False
        if self.position_reached and abs(yaw_error) < math.radians(cfg.yaw_tolerance_deg):
            return ApproachStep(Command(), distance, yaw_error, True)
        if self.can_strafe:
            command = self._omni(ex, ey, distance, yaw_error, turn_last)
        else:
            command = self._diff(ex, ey, distance, yaw_error)
        turn = 0.0
        if command.vx == command.vy == 0.0 and command.wz != 0.0:  # in place: onto the yaw
            reached = self.position_reached or self.can_strafe or distance < 1e-9
            turn = yaw_error if reached else self._bearing(ex, ey)
        return ApproachStep(command, distance, yaw_error, False, turn)

    def _speed(self, distance: float) -> float:
        cfg = self.config
        return min(cfg.max_speed, max(cfg.min_speed, cfg.kp_xy * distance))

    def _omni(self, ex, ey, distance, yaw_error, turn_last=False) -> Command:
        if self.position_reached or distance < 1e-9:
            return Command(0.0, 0.0, self.yaw_rate(yaw_error))
        speed = self._speed(distance)
        wz = 0.0 if turn_last else self.yaw_rate(yaw_error)
        return Command(speed * ex / distance, speed * ey / distance, wz)

    @staticmethod
    def _bearing(ex, ey) -> float:
        """Return the heading error (rad) of a diff robot driving to the target (or back)."""
        bearing = math.atan2(ey, ex)
        return angle_diff(bearing, math.pi) if abs(bearing) > math.pi / 2.0 else bearing

    def _diff(self, ex, ey, distance, yaw_error) -> Command:
        if self.position_reached:
            return Command(0.0, 0.0, self.yaw_rate(yaw_error))
        bearing = self._bearing(ex, ey)
        direction = -1.0 if abs(math.atan2(ey, ex)) > math.pi / 2.0 else 1.0
        if abs(bearing) > DIFF_TURN_FIRST:
            return Command(0.0, 0.0, self.yaw_rate(bearing))
        speed = direction * self._speed(distance) * math.cos(bearing)
        return Command(speed, 0.0, self.yaw_rate(bearing))

    def yaw_rate(self, error: float) -> float:
        """Proportional yaw rate with a small floor so the last degrees still converge."""
        cfg = self.config
        if abs(error) < math.radians(cfg.yaw_tolerance_deg):
            return 0.0
        rate = max(abs(cfg.kp_yaw * error), MIN_YAW_RATE)
        return math.copysign(min(rate, cfg.max_yaw_rate), error)
