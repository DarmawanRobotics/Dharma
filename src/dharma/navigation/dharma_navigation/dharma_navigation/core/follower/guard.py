"""Motion guard on the 360 deg safety scan, with the braking model of dharma_utils.safety."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.config.follower import SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.state import ScanInput
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import (
    TURN_MARGIN_M,
    brakes_into,
    rotation_room,
    separation_speed,
    stopping_distance,
    stopping_yaw_rate,
    swept_clearance,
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

    def __init__(self, robot: RobotProfile, config: SafetyConfig, turn_margin=TURN_MARGIN_M):
        self.robot = robot
        self.config = config
        self.turn_margin = turn_margin  # m a turn may swing the body into unseen directions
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
        """Return the highest speed (m/s) for the free distances of free()."""
        return min(self.allowed_speed(body), self.allowed_speed(band, self.config.pass_margin))

    def reach(self) -> float:
        """Return how far beyond the body (m) a point can limit a command at full speed."""
        lim, cfg = self.robot.limits, self.config
        speed = math.hypot(lim.max_vx, lim.max_vy)
        braking = lim.reaction_time + speed / lim.max_decel
        stop = stopping_distance(speed, lim.max_decel, lim.reaction_time)
        margins = cfg.stop_margin + cfg.pass_margin + cfg.lateral_margin
        return (
            stop + cfg.human_speed * braking + margins + self.robot.footprint.circumscribed_radius
        )

    def sweeps(self, command: Command, points: np.ndarray) -> bool:
        """Return True when the body, braking from command on its arc, enters an unseen point."""
        # the same check as the mux's field in AUTO (dharma_utils.safety), so both agree
        robot = self.robot
        return brakes_into(robot.footprint, robot.limits, command, points, self.turn_margin)

    def limit(
        self, command: Command, points: np.ndarray, blocked: bool, unseen: np.ndarray | None = None
    ) -> Guarded:
        """Return the command limited by obstacle points (robot frame) and directions unseen."""
        if blocked:
            return Guarded(Command(), 0.0, True)
        guarded = self._limit(command, points)
        if unseen is not None and self.sweeps(guarded.command, unseen):
            # the whole command stops: a slower one would still creep into the unseen direction;
            # a refused turn stalls too, so the follower goes BLOCKED and replans
            stalled = command.speed > STALL_SPEED or abs(command.wz) > 1e-6
            return Guarded(Command(), 0.0, stalled)
        return guarded

    def scan_limit(self, command: Command, scan: ScanInput) -> Guarded:
        """Return the command limited by the scan; directions without data only on its arc."""
        return self.limit(command, scan.seen_points, scan.blocked, scan.unseen)

    def _limit(self, command: Command, points: np.ndarray) -> Guarded:
        fp, limits = self.robot.footprint, self.robot.limits
        speed = command.speed
        vx, vy, clearance = command.vx, command.vy, math.inf
        if speed > 1e-6:
            body, clearance = self.free(command.vx / speed, command.vy / speed, points)
            scale = min(1.0, self.speed_for(body, clearance) / speed)
            vx, vy = vx * scale, vy * scale
        wz = command.wz
        if abs(wz) > 1e-6:
            room = rotation_room(
                fp, points, wz, limits.turn_drift, limits.turn_front_clearance
            ) - math.radians(self.config.yaw_margin_deg)
            allowed = stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)
            wz = math.copysign(min(abs(wz), allowed), wz)
        stalled = speed > STALL_SPEED and math.hypot(vx, vy) < STALL_SPEED
        return Guarded(Command(vx, vy, wz), clearance, stalled)
