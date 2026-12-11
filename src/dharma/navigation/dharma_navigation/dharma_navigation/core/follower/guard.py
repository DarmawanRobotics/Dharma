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
    KnownFreeConfig,
    UnseenSpace,
    box_distance,
    brakes_into,
    known_free_limit,
    separation_speed,
    stopping_distance,
    swept_clearance,
    turn_rate,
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

    def __init__(
        self, robot: RobotProfile, config: SafetyConfig, turn_margin=TURN_MARGIN_M, known_free=None
    ):
        self.robot = robot
        self.config = config
        self.turn_margin = turn_margin  # m a turn may swing the body into unseen directions
        self.lateral_margin = config.lateral_margin
        self.known_free = known_free or KnownFreeConfig()  # applies to scans with unseen space

    def allowed_speed(
        self, clearance: float, margin: float | None = None, human_speed: float | None = None
    ) -> float:
        """Return the highest speed (m/s) for a free distance (m) kept margin (stop_margin)."""
        limits = self.robot.limits
        room = clearance - (self.config.stop_margin if margin is None else margin)
        human = self.config.human_speed if human_speed is None else human_speed
        return separation_speed(room, limits.max_decel, limits.reaction_time, human)

    def free(
        self, ux: float, uy: float, points: np.ndarray, lateral_margin: float | None = None
    ) -> tuple[float, float]:
        """Return the free distances (m) along (ux, uy) of the body and of its margin band."""
        fp = self.robot.footprint
        lateral = self.lateral_margin if lateral_margin is None else lateral_margin
        body = swept_clearance(fp, ux, uy, points)
        band = swept_clearance(fp, ux, uy, points, lateral)
        return body, band

    def speed_for(self, body: float, band: float) -> float:
        """Return the highest speed (m/s) for the free distances of free()."""
        return min(self.allowed_speed(body), self.allowed_speed(band, self.config.pass_margin))

    def static_free(self, ux: float, uy: float, points: np.ndarray) -> tuple[float, float]:
        """Return free() for static obstacles: their band is static_lateral_margin wide."""
        return self.free(ux, uy, points, self.config.static_lateral_margin)

    def static_speed_for(self, body: float, band: float) -> float:
        """Return speed_for() for static obstacles: static_pass_margin, no person allowance."""
        cfg = self.config
        ahead = self.allowed_speed(body, human_speed=0.0)
        return min(ahead, self.allowed_speed(band, cfg.static_pass_margin, human_speed=0.0))

    def static_cap(self, points: np.ndarray) -> float:
        """Return the speed cap (m/s) near static obstacles (inf: none within the distance)."""
        cfg = self.config
        if cfg.static_slow_distance <= 0.0 or not len(points):
            return math.inf
        fp = self.robot.footprint
        near = float(box_distance(fp, points).min())
        for centre, box in fp.boxes():
            near = min(near, float(box_distance(box, points - centre).min()))
        return cfg.static_slow_speed if near <= cfg.static_slow_distance else math.inf

    def slowed(self, guarded: Guarded, static: np.ndarray) -> Guarded:
        """Return guarded with its translation capped near static obstacles (static_cap)."""
        out, cap = guarded.command, self.static_cap(static)
        speed = out.speed
        if speed <= cap:
            return guarded
        scale = cap / speed
        command = Command(out.vx * scale, out.vy * scale, out.wz)
        return Guarded(command, guarded.clearance, guarded.stalled)

    def split(self, scan: ScanInput) -> tuple[ScanInput, np.ndarray | None]:
        """Return (the scan of the obstacles not known static, the static centres or None)."""
        # None: today's rules for every obstacle (static rule off, or no perception/safety_moving)
        if not self.config.static_enabled or scan.still is None:
            return scan, None
        return scan.moving, scan.static_centres

    def reach(self) -> float:
        """Return how far beyond the body (m) a point can limit a command at full speed."""
        lim, cfg = self.robot.limits, self.config
        speed = math.hypot(lim.max_vx, lim.max_vy)
        braking = lim.reaction_time + speed / lim.max_decel
        stop = stopping_distance(speed, lim.max_decel, lim.reaction_time)
        margins = cfg.stop_margin + cfg.pass_margin + cfg.lateral_margin
        return stop + cfg.human_speed * braking + margins + self.robot.footprint.reach_radius

    def sweeps(self, command: Command, points: np.ndarray) -> bool:
        """Return True when the body, braking from command on its arc, enters an unseen point."""
        # the same check as the mux's field in AUTO (dharma_utils.safety), so both agree
        robot = self.robot
        return brakes_into(robot.footprint, robot.limits, command, points, self.turn_margin)

    def limit(
        self,
        command: Command,
        points: np.ndarray,
        blocked: bool,
        unseen: np.ndarray | None = None,
        static: np.ndarray | None = None,
    ) -> Guarded:
        """Return the command limited by obstacle points (robot frame) and directions unseen."""
        # static: obstacle points known static, kept with the static_* margins (points: the rest)
        if blocked:
            return Guarded(Command(), 0.0, True)
        guarded = self._limit(command, points, static)
        if unseen is not None and self.sweeps(guarded.command, unseen):
            # the whole command stops: a slower one would still creep into the unseen direction;
            # a refused turn stalls too, so the follower goes BLOCKED and replans
            stalled = command.speed > STALL_SPEED or abs(command.wz) > 1e-6
            return Guarded(Command(), 0.0, stalled)
        return guarded

    def scan_limit(self, command: Command, scan: ScanInput, measured=None) -> Guarded:
        """Return the command limited by the scan, its unseen space and the measured motion."""
        moving, static = self.split(scan)
        guarded = self.limit(command, moving.seen_points, scan.blocked, scan.unseen, static)
        if static is not None:
            guarded = self.slowed(guarded, static)
        if scan.unknown is not None:
            guarded = self.known(guarded, command, scan.unknown)
        if measured is not None and self.config.check_measured:
            guarded = self._measured(guarded, command, measured, scan)
        return guarded

    def known(self, guarded: Guarded, command: Command, space: UnseenSpace) -> Guarded:
        """Return guarded limited by the known-free rule (dharma_utils.safety, as the mux)."""
        limits, human = self.robot.limits, self.config.human_speed
        out = Command(*known_free_limit(guarded.command, limits, space, self.known_free, human))
        if out == guarded.command:
            return guarded
        stalled = command.speed > STALL_SPEED and out.speed < STALL_SPEED
        return Guarded(out, guarded.clearance, guarded.stalled or stalled)

    def _measured(self, guarded: Guarded, command: Command, measured, scan) -> Guarded:
        """Stop the translation while measured motion beyond the command has no room."""
        # only the excess counts (coasting, creep during a slide, drift): the measured motion
        # outside the commanded direction and beyond its speed, past safety.measured_deadband,
        # so the sway of a legged body beside a wall never stops a clear parallel motion
        out = guarded.command
        ex, ey = excess(out, measured)
        speed = math.hypot(ex, ey)
        if speed <= max(self.config.measured_deadband, STALL_SPEED):
            return guarded
        moving = Command(ex, ey, 0.0)
        others, static = self.split(scan)
        held = self.limit(moving, others.seen_points, scan.blocked, static=static)
        if scan.unknown is not None:
            held = self.known(held, moving, scan.unknown)
        if held.command.speed >= speed - 1e-6:
            return guarded
        if out.vx * ex + out.vy * ey < 0.0:
            return guarded  # a command away from the excess motion stays
        clearance = min(guarded.clearance, held.clearance)
        return Guarded(Command(0.0, 0.0, out.wz), clearance, command.speed > STALL_SPEED)

    def _limit(self, command: Command, points: np.ndarray, static=None) -> Guarded:
        limits = self.robot.limits
        speed = command.speed
        vx, vy, clearance = command.vx, command.vy, math.inf
        if speed > 1e-6:
            ux, uy = command.vx / speed, command.vy / speed
            body, clearance = self.free(ux, uy, points)
            allowed = self.speed_for(body, clearance)
            if static is not None and len(static):
                still, band = self.static_free(ux, uy, static)
                allowed = min(allowed, self.static_speed_for(still, band))
                clearance = min(clearance, band)
            scale = min(1.0, allowed / speed)
            vx, vy = vx * scale, vy * scale
        wz = command.wz
        if abs(wz) > 1e-6:  # a creeping body: checked at the rate it is cut to, or refused
            if static is not None and len(static):
                points = np.vstack((points, static))  # a turn keeps today's room to everything
            margin = math.radians(self.config.yaw_margin_deg)
            wz = math.copysign(turn_rate(self.robot.footprint, points, wz, limits, margin), wz)
        stalled = speed > STALL_SPEED and math.hypot(vx, vy) < STALL_SPEED
        return Guarded(Command(vx, vy, wz), clearance, stalled)


def excess(command: Command, measured) -> tuple[float, float]:
    """Return the measured translation that the command does not ask for (m/s, robot frame)."""
    mx, my = float(measured.vx), float(measured.vy)
    speed = command.speed
    if speed <= 1e-6:
        return mx, my  # nothing commanded: all of it (coasting)
    ux, uy = command.vx / speed, command.vy / speed
    along = min(max(mx * ux + my * uy, 0.0), speed)  # the part the command asks for
    return mx - along * ux, my - along * uy
