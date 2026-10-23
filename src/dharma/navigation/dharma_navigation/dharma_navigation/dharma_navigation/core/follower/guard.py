"""
Motion guard on the 360 deg safety scan, with the braking model of dharma_utils.safety.

Every command, in every phase (following, joining, final approach), is checked along the
direction it moves the footprint: the translation is limited to the speed that still stops
stop_margin before the first obstacle, the yaw rate to the rate that stops yaw_margin before
the footprint would sweep into one. Blocked sectors are obstacles at the robot: a blind scan
stops everything.
"""

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.config.follower import SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import (
    rotation_room,
    stopping_speed,
    stopping_yaw_rate,
    translation_clearance,
)

STALL_SPEED = 0.03


@dataclass(frozen=True)
class Guarded:
    """A guarded command, the free distance along it and whether it was cut to a stop."""

    command: Command
    clearance: float
    stalled: bool


class MotionGuard:
    """Limit commands by the safety scan."""

    def __init__(self, robot: RobotProfile, config: SafetyConfig, lateral_margin: float = 0.05):
        self.robot = robot
        self.config = config
        self.lateral_margin = lateral_margin

    def limit(self, command: Command, points: np.ndarray, blocked: bool) -> Guarded:
        """Return the command limited by obstacle points (robot frame) and blocked sectors."""
        if blocked:
            return Guarded(Command(), 0.0, True)
        fp, limits = self.robot.footprint, self.robot.limits
        speed = math.hypot(command.vx, command.vy)
        vx, vy, clearance = command.vx, command.vy, math.inf
        if speed > 1e-6:
            ux, uy = command.vx / speed, command.vy / speed
            clearance = translation_clearance(fp, ux, uy, points, self.lateral_margin)
            room = clearance - self.config.stop_margin
            allowed = stopping_speed(room, limits.max_decel, limits.reaction_time)
            scale = min(1.0, allowed / speed)
            vx, vy = vx * scale, vy * scale
        wz = command.wz
        if abs(wz) > 1e-6:
            room = rotation_room(fp, points, wz) - math.radians(self.config.yaw_margin_deg)
            allowed = stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)
            wz = math.copysign(min(abs(wz), allowed), wz)
        stalled = speed > STALL_SPEED and math.hypot(vx, vy) < STALL_SPEED
        return Guarded(Command(vx, vy, wz), clearance, stalled)
