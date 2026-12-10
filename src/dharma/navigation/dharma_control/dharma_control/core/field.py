"""Protective field: limit a command to what the robot can still stop within."""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import math

import numpy as np

from dharma_control.core.arc import ArcCheck
from dharma_control.core.blind import enters, sees_nothing
from dharma_control.core.command import ZERO, Command, speed_ratio
from dharma_control.core.config import FieldConfig
from dharma_control.core.scan import NO_POINTS, ScanState, ScanView
from dharma_control.core.static import arc_scale, floors, slowed, split, static_size
from dharma_utils.robot import Footprint, RobotProfile
from dharma_utils.safety import (
    TURN_MARGIN_M,
    KnownFreeConfig,
    known_free_limit,
    person_share,
    protective_distance,
    separation_speed,
    swept_clearance,
    turn_rate,
)

EPS = 1e-6


class FieldState(Enum):
    """What the field did to the command (ControlStatus.FIELD_*)."""

    OFF = 'off'
    CLEAR = 'clear'
    LIMITED = 'limited'
    STOP = 'stop'
    STALE = 'stale'
    BLIND = 'blind'


@dataclass(frozen=True)
class FieldResult:
    """The limited command, the field state, clearance (m, inf: clear) and the applied scale."""

    command: Command
    state: FieldState
    clearance: float = math.inf
    scale: float = 1.0


class ProtectiveField:
    """Speed and separation monitoring on the 360 deg safety scan."""

    def __init__(
        self, robot: RobotProfile, config: FieldConfig, turn_margin=TURN_MARGIN_M, known_free=None
    ):
        self.footprint = robot.footprint
        self.limits = robot.limits
        self.turn_margin = turn_margin  # m a turn may swing the body into unseen sectors (AUTO)
        self.known_free = known_free or KnownFreeConfig()  # applies to views with unseen space
        self.raised: dict = {}  # sizes below field.min_gap: name -> (set, used)
        self.config = config

    @property
    def config(self) -> FieldConfig:
        """The field configuration; a new one (sizes changed while running) applies at once."""
        return self._config

    @config.setter
    def config(self, config: FieldConfig):
        config = self._floored(config)
        straight = config.arc_extension == 'straight'
        self.arc = ArcCheck(self.footprint, self.limits, config.lateral_margin, straight=straight)
        lateral = static_size(config.static_lateral_margin, config.lateral_margin)
        self.static_arc = ArcCheck(self.footprint, self.limits, lateral, straight=straight)
        self._config = config  # after the arcs: a command never sees a width the arc lacks

    def settings(self) -> dict:
        """Return the sizes the field uses now (field view, the app's field settings)."""
        cfg = self._config
        names = ('margin', 'remote_margin', 'lateral_margin', 'yaw_margin')
        sizes = {n: round(float(getattr(cfg, n)), 3) for n in names}
        out = {**sizes, 'in_remote': cfg.in_remote}
        raised = {n: gu for n, gu in self.raised.items() if n in names}  # the app's sizes only
        if raised:  # sizes below a floor: [given, used] each (the app's field_size)
            out['raised'] = {n: [round(float(g), 3), u] for n, (g, u) in raised.items()}
        return out

    def limit(self, cmd: Command, view: ScanView, remote: bool) -> FieldResult:
        """Return the command limited for the scan view; remote selects REMOTE behaviour."""
        result = self._limit(cmd, view, remote)
        space = view.unseen
        skip = result.state in (FieldState.OFF, FieldState.STALE)
        if space is None or skip or (remote and not self.config.unseen_in_remote):
            return result
        human = self.config.human_speed
        out = Command(
            *known_free_limit(result.command, self.limits, space, self.known_free, human)
        )
        if out == result.command:
            return result
        out = self._stopped_below_minimum(out)
        state = FieldState.BLIND if result.state is FieldState.BLIND else _state(cmd, out)
        return FieldResult(out, state, result.clearance, speed_ratio(cmd, out))

    def _limit(self, cmd: Command, view: ScanView, remote: bool) -> FieldResult:
        """Return limit() without the known-free rule."""
        if view.state is not ScanState.OK:
            return self._degraded(cmd, view, remote)
        moving, static = split(view, self.config)
        clearance = self.clearance(cmd, moving, static)
        if remote and not self.config.in_remote:
            return FieldResult(cmd, FieldState.OFF, clearance)
        margin = self.config.remote_margin if remote else self.config.margin
        out = self.apply(cmd, moving, margin, self.creep_speed(remote), static)
        return FieldResult(out, _state(cmd, out), clearance, speed_ratio(cmd, out))

    def creep_speed(self, remote: bool) -> float:
        """Return the speed (m/s) below which the person allowance shrinks (0: never, AUTO)."""
        return self.config.remote_creep_speed if remote else 0.0

    def clearance(self, cmd: Command, points: np.ndarray, static=NO_POINTS) -> float:
        """Free distance (m) of the footprint along the commanded translation (inf: none)."""
        speed = cmd.speed
        if speed <= EPS:
            return math.inf
        ux, uy = cmd.vx / speed, cmd.vy / speed
        free = swept_clearance(self.footprint, ux, uy, points, self.config.lateral_margin)
        if len(static):
            lateral = self.static_arc.lateral_margin
            free = min(free, swept_clearance(self.footprint, ux, uy, static, lateral))
        return free

    def apply(self, cmd: Command, points, margin: float, creep=0.0, static=NO_POINTS) -> Command:
        """Limit translation, rotation and their combination for obstacle points (robot frame)."""
        # points: moving obstacles (all without field.static_enabled); static: the static ones,
        # passed closer (dharma_control.core.static)
        cmd = slowed(cmd, static, self.footprint, self.config)
        gap = static_size(self.config.static_margin, margin)  # static: no person allowance
        vx, vy = self._translation(cmd, points, margin, creep, static, gap)
        # a steering command's turn is checked along its arc below, not as a turn in place; one
        # whose translation is stopped turns in place: its turn is checked as one
        steering = self._steering(cmd) and math.hypot(vx, vy) >= self.config.min_speed
        turning = np.vstack((points, static)) if len(static) else points
        out = Command(vx, vy, cmd.wz if steering else self._rotation(cmd.wz, turning))
        lim = self.limits
        person = self.config.human_speed * (lim.reaction_time + self.arc.braking_time(out))
        person *= person_share(out.speed, creep)
        arcs, yaw = (self.arc, self.static_arc), self.config.yaw_margin
        scale = arc_scale(arcs, out, points, margin + person, static, gap, yaw)
        if scale >= 1.0:
            return out
        if steering and vx == cmd.vx and vy == cmd.vy:
            return Command(vx, vy, 0.0)  # the turn does not fit, the lane straight on is clear
        return self._stopped_below_minimum(out.scaled(scale))

    def _stopped_below_minimum(self, out: Command) -> Command:
        """Return out with a translation below min_speed and a turn below min_yaw_rate at 0."""
        vx, vy, wz = out.vx, out.vy, out.wz
        if out.speed < self.config.min_speed:
            vx = vy = 0.0
        if abs(wz) < self.config.min_yaw_rate:
            wz = 0.0
        return Command(vx, vy, wz)

    def _floored(self, config: FieldConfig) -> FieldConfig:
        """Return config with sizes raised to field.min_gap and min_yaw_gap (raised: changed)."""
        gap, lim = config.min_gap, self.limits
        self.raised, floor = {}, floors(config)
        if gap > 0.0:
            creep = config.remote_creep_speed
            stop = protective_distance(
                config.min_speed, lim.max_decel, lim.reaction_time, config.human_speed, creep
            )
            floor.update(
                margin=gap,
                remote_margin=max(0.0, gap - stop),  # the REMOTE stop gap is this plus stop
                lateral_margin=gap,
            )
        if config.min_yaw_gap > 0.0:
            floor['yaw_margin'] = config.min_yaw_gap
        low = {n: f for n, f in floor.items() if getattr(config, n) < f - 1e-9}
        self.raised = {n: (getattr(config, n), round(f, 3)) for n, f in low.items()}
        return replace(config, **low)

    def _steering(self, cmd: Command) -> bool:
        """Return True for a steering command under steer_straight: it moves more than it turns."""
        if not self.config.steer_straight or cmd.speed < self.config.min_speed:
            return False
        return abs(cmd.wz) * self.footprint.circumscribed_radius <= cmd.speed

    def capped(self, cmd: Command, speed: float) -> Command:
        """Scale the command so no point of the footprint moves faster than speed (m/s)."""
        fastest = cmd.speed + abs(cmd.wz) * self.footprint.reach_radius  # parts too
        if fastest <= speed:
            return cmd
        return cmd.scaled(speed / fastest)

    def _translation(
        self, cmd: Command, points, margin: float, creep: float, static=NO_POINTS, gap=0.0
    ) -> tuple:
        speed = cmd.speed
        if speed <= EPS:
            return cmd.vx, cmd.vy
        room = self.clearance(cmd, points) - margin
        lim = self.limits
        human = self.config.human_speed
        allowed = separation_speed(room, lim.max_decel, lim.reaction_time, human, creep)
        if len(static):  # a static obstacle: the robot's own stop, no person walking in
            room = self.clearance(cmd, NO_POINTS, static) - gap
            free = separation_speed(room, lim.max_decel, lim.reaction_time, 0.0, creep)
            allowed = min(allowed, free)
        if allowed >= speed:
            return cmd.vx, cmd.vy
        if allowed < self.config.min_speed:
            return 0.0, 0.0
        scale = allowed / speed
        return cmd.vx * scale, cmd.vy * scale

    def _rotation(self, wz: float, points: np.ndarray) -> float:
        """Limit the yaw rate by the free turning angle of the footprint (finding C1)."""
        if abs(wz) <= EPS:
            return wz
        # the follower's guard cuts the same way (turn_rate): a creeping body at the rate it is
        # cut to, never slower than MIN_TURN_RATE
        allowed = turn_rate(self.footprint, points, wz, self.limits, self.config.yaw_margin)
        if allowed >= abs(wz):
            return wz
        if allowed < self.config.min_yaw_rate:
            return 0.0
        return math.copysign(allowed, wz)

    def _degraded(self, cmd: Command, view: ScanView, remote: bool) -> FieldResult:
        """STALE or BLIND: AUTO moves only away from sectors without data; REMOTE goes slower."""
        state = FieldState.STALE if view.state is ScanState.STALE else FieldState.BLIND
        if not remote:
            if state is FieldState.STALE or sees_nothing(view):
                return FieldResult(ZERO, state, 0.0, 0.0)
            moving, static = split(view, self.config)
            out = self.apply(cmd, moving, self.config.margin, static=static)
            if enters(self.footprint, self.limits, out, view, self.turn_margin):
                out = ZERO  # a slower command would still creep into the sector
            return FieldResult(out, state, 0.0, speed_ratio(cmd, out))
        out = self.capped(cmd, self.config.remote_degraded_speed)
        if self.config.in_remote:
            if state is FieldState.BLIND:
                creep, (moving, static) = self.creep_speed(True), split(view, self.config)
                out = self.apply(out, moving, self.config.remote_margin, creep, static)
            if self.config.remote_unseen_hold:  # S9: no data counts as an obstacle at the body
                if _toward_unseen(out, view):
                    out = Command(0.0, 0.0, out.wz)
                unseen = _unseen_ring(self.footprint, view)
                out = Command(out.vx, out.vy, self._rotation(out.wz, unseen))
        return FieldResult(out, state, 0.0, speed_ratio(cmd, out))


def _toward_unseen(cmd: Command, view: ScanView) -> bool:
    """Return True when the translation heads toward a sector without fresh data (S9)."""
    if cmd.speed <= EPS:
        return False
    angles = view.blocked_angles
    if view.state is ScanState.STALE or (view.blocked and angles.size == 0):
        return True  # no sector is known to be seen: every one counts as blocked
    heading = math.atan2(cmd.vy, cmd.vx)
    return bool(np.any(np.cos(angles - heading) > -math.sin(0.5 * view.sector_width)))


def _unseen_ring(footprint: Footprint, view: ScanView) -> np.ndarray:
    """Return points in the ring the turning body sweeps, in every sector without data (S9)."""
    angles = view.blocked_angles
    if view.state is ScanState.STALE or angles.size == 0:
        angles = np.radians(np.arange(0.0, 360.0, 1.0))  # no sector is known to be seen
    else:
        edges = np.linspace(-0.5, 0.5, 5) * view.sector_width
        angles = (angles[:, None] + edges[None, :]).ravel()
    radii = np.linspace(footprint.inscribed_radius, footprint.circumscribed_radius, 12)
    a, r = np.meshgrid(angles, radii)
    points = np.column_stack(((r * np.cos(a)).ravel(), (r * np.sin(a)).ravel()))
    return points[~footprint.contains(points)]


def _state(cmd: Command, out: Command) -> FieldState:
    if out == cmd:
        return FieldState.CLEAR
    if out == ZERO:
        return FieldState.STOP
    return FieldState.LIMITED
