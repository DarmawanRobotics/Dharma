"""
Motion guard on the 360 deg safety scan, with the braking model of dharma_utils.safety.

Every command, in every phase (following, joining, final approach), is checked along the
direction it moves the footprint: the footprint at its own orientation is swept along the
commanded translation (core.sweep, the point model of the control mux field), and the
translation is limited to the speed that still stops stop_margin before the first point the
body would hit, and pass_margin (the field's margin) before the first point it would pass
closer than lateral_margin, while a person walks toward the robot at human_speed (ISO/TS 15066
speed and separation, core.separation); the yaw rate is limited to
the rate that stops yaw_margin before the footprint would turn into a point. The points are
the sector centres, as the field sees them. Blocked sectors are obstacles at the robot: a
blind scan stops everything.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.config.follower import SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.separation import separation_speed
from dharma_navigation.core.sweep import swept_clearance
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import rotation_room, stopping_yaw_rate

STALL_SPEED = 0.03


@dataclass(frozen=True)
class Guarded:
    """A guarded command, the free distance along it and whether it was cut to a stop."""

    command: Command
    clearance: float
    stalled: bool


class MotionGuard:
    """Limit commands by the safety scan."""

    def __init__(self, robot: RobotProfile, config: SafetyConfig):
        self.robot = robot
        self.config = config
        self.lateral_margin = config.lateral_margin

    def allowed_speed(self, clearance: float, margin: float | None = None) -> float:
        """Return the highest speed (m/s) for a free distance (m) kept margin (stop_margin)."""
        limits = self.robot.limits
        room = clearance - (self.config.stop_margin if margin is None else margin)
        return separation_speed(
            room, limits.max_decel, limits.reaction_time, self.config.human_speed
        )

    def free(self, ux: float, uy: float, points: np.ndarray) -> tuple[float, float]:
        """Return the free distances (m) along (ux, uy) of the body and of its margin band."""
        fp = self.robot.footprint
        body = swept_clearance(fp, ux, uy, points)
        band = swept_clearance(fp, ux, uy, points, self.lateral_margin)
        return body, band

    def speed_for(self, body: float, band: float) -> float:
        """
        Return the highest speed (m/s) for the free distances of free().

        A point the body would hit is stopped for stop_margin short; a point the body passes
        within lateral_margin is held like the control field holds it (pass_margin short), so
        the guard refuses no pass the field allows.
        """
        return min(self.allowed_speed(body), self.allowed_speed(band, self.config.pass_margin))

    def limit(self, command: Command, points: np.ndarray, blocked: bool) -> Guarded:
        """Return the command limited by obstacle points (robot frame) and blocked sectors."""
        if blocked:
            return Guarded(Command(), 0.0, True)
        fp, limits = self.robot.footprint, self.robot.limits
        speed = math.hypot(command.vx, command.vy)
        vx, vy, clearance = command.vx, command.vy, math.inf
        if speed > 1e-6:
            body, clearance = self.free(command.vx / speed, command.vy / speed, points)
            scale = min(1.0, self.speed_for(body, clearance) / speed)
            vx, vy = vx * scale, vy * scale
        wz = command.wz
        if abs(wz) > 1e-6:
            room = rotation_room(fp, points, wz) - math.radians(self.config.yaw_margin_deg)
            allowed = stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)
            wz = math.copysign(min(abs(wz), allowed), wz)
        stalled = speed > STALL_SPEED and math.hypot(vx, vy) < STALL_SPEED
        return Guarded(Command(vx, vy, wz), clearance, stalled)
