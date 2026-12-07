"""Motion guard on the 360 deg safety scan, with the braking model of dharma_utils.safety."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.config.blind import TURN_MARGIN_M
from dharma_navigation.core.config.follower import SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.planning.blind import covers, leads_into
from dharma_navigation.core.scan import UNSEEN_GAP, UNSEEN_STEP
from dharma_navigation.core.separation import separation_speed
from dharma_navigation.core.sweep import swept_clearance
from dharma_utils.math import Pose2D
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import rotation_room, stopping_distance, stopping_yaw_rate

STALL_SPEED = 0.03
ARC_STEPS = 24  # poses checked along the braking arc
LEAD_M = UNSEEN_GAP + UNSEEN_STEP  # the leading side is checked at least this far (m)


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
        lim, fp = self.robot.limits, self.robot.footprint
        speed, turn = math.hypot(command.vx, command.vy), abs(command.wz)
        if len(points) == 0 or (speed <= 1e-6 and turn <= 1e-6):
            return False
        heading = (command.vx, command.vy) if speed > 1e-6 else (0.0, 0.0)

        def arc(cmd: Command, duration: float):
            dt = duration / ARC_STEPS
            step, pose = Pose2D(cmd.vx * dt, cmd.vy * dt, cmd.wz * dt), Pose2D(0, 0, 0)
            for _ in range(ARC_STEPS):
                pose = pose @ step
                yield pose.inverse().apply(points)

        # braking keeps the curvature: the slower of the two stops sets the extent of the arc
        horizon = lim.reaction_time + max(speed / lim.max_decel, turn / lim.max_yaw_accel) / 2.0
        if any(covers(fp, local, heading, self.turn_margin) for local in arc(command, horizon)):
            return True
        # the unseen points start a gap beyond the body: the leading side is checked over at
        # least that gap, or a command braking within it would creep into them without end
        lead = LEAD_M / speed if speed > 1e-6 else 0.0
        return lead > horizon and any(leads_into(fp, p, heading) for p in arc(command, lead))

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
            stalled = math.hypot(command.vx, command.vy) > STALL_SPEED or abs(command.wz) > 1e-6
            return Guarded(Command(), 0.0, stalled)
        return guarded

    def scan_limit(self, command: Command, scan: ScanInput) -> Guarded:
        """Return the command limited by the scan; directions without data only on its arc."""
        return self.limit(command, scan.seen_points, scan.blocked, scan.unseen)

    def _limit(self, command: Command, points: np.ndarray) -> Guarded:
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
