"""Tracking one route: progress, speed profile, path shift, avoidance mode and controller."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math

import numpy as np

from dharma_navigation.core.avoidance.base import AvoidanceOut
from dharma_navigation.core.avoidance_modes import AVOIDANCE_MODES
from dharma_navigation.core.config.follower import FollowerConfig, RegulatorConfig
from dharma_navigation.core.controllers.base import Bias, Command, PathController, TrackRequest
from dharma_navigation.core.follower.corner import CornerTurn
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.path.profile import ProfileLimits, speed_at, speed_profile
from dharma_navigation.core.path.progress import RouteProgress
from dharma_navigation.core.path.route import Route
from dharma_navigation.core.shift.path_shift import HOLD_SPEED, PathShift, ShiftOutput
from dharma_utils.math import Pose2D
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import separation_speed


@dataclass(frozen=True)
class TrackOut:
    """One tracking step."""

    command: Command
    speed: float
    shift: ShiftOutput | None = None
    debug: dict = field(default_factory=dict)
    heading_error: float | None = None  # rad the controller's turn heads for (None: unknown)


class SpeedRegulator:
    """Slow down while turning harder than a reference yaw rate (signed error, clamped sum)."""

    def __init__(self, config: RegulatorConfig):
        self.config = config
        self.integral = 0.0

    def reset(self):
        """Forget the integral (new route)."""
        self.integral = 0.0

    def scale(self, yaw_rate: float, dt: float) -> float:
        """Return the 0..1 speed factor for a commanded yaw rate."""
        cfg = self.config
        error = abs(yaw_rate) - cfg.reference_yaw_rate
        limit = cfg.integral_limit
        self.integral = max(-limit, min(limit, self.integral + error * max(dt, 0.0)))
        correction = cfg.kp * error + cfg.ki * self.integral
        return max(cfg.min_scale, min(1.0, 1.0 - correction))


def profile_limits(config: FollowerConfig, robot: RobotProfile) -> ProfileLimits:
    """Return the speed profile limits: the follower's, never above the robot's."""
    speed, limits = config.speed, robot.limits
    cruise = min(speed.cruise, limits.max_vx if limits.max_vx > 0 else speed.cruise)
    return ProfileLimits(
        cruise=cruise,
        min_speed=min(speed.min_speed, cruise),
        approach=min(speed.approach_speed, cruise),
        lateral_accel=speed.lateral_accel,
        accel=min(speed.accel, limits.max_accel),
        decel=min(speed.decel, limits.max_decel),
        reaction_time=limits.reaction_time,
    )


class Tracker:
    """Follow one route with a controller."""

    def __init__(
        self,
        route: Route,
        robot: RobotProfile,
        config: FollowerConfig,
        controller: PathController,
        mode_config=None,
    ):
        self.route = route
        self.robot = robot
        self.config = config
        self.controller = controller
        self.progress = RouteProgress(route)
        self.profile = speed_profile(route, profile_limits(config, robot))
        self.shift = PathShift(route, robot, config.path_shift, config.safety.static_enabled)
        self.regulator = SpeedRegulator(config.regulator)
        self.corner = CornerTurn(config.approach)  # used with directions without data only
        self.mode = AVOIDANCE_MODES.create(config.avoidance_mode, robot, mode_config)
        self.lane = 0.0  # m, +left: the controller's lane, at most path_shift.max_lead ahead
        self.stepped_at: float | None = None  # when step() drove the controller last

    @property
    def shifting(self) -> bool:
        """True when obstacles are passed by sliding sideways (never under an avoiding one)."""
        return not self.controller.avoids and self.mode.shifts(self.controller)

    @property
    def needs_avoidance(self) -> bool:
        """True when the robot holds without navigation/avoidance (the mode needs it)."""
        return self.mode.needs_avoidance and not self.controller.avoids

    @property
    def shift_offset(self) -> float:
        """Path shift's committed offset (m, +left); 0 when it does not run."""
        return self.shift.offset if self.shifting else 0.0

    @property
    def offset(self) -> float:
        """The lateral offset the robot is meant to be at (m, +left)."""
        # path shift's, or the lane of a controller that avoids itself: NeuPAN on its lane beside
        # the route is not off path
        return self.lane if self.controller.avoids else self.shift_offset

    def follow_lane(self, lateral: float):
        """Move toward the controller's lane, at most path_shift.max_lead ahead of the robot."""
        # NeuPAN's lane jumps (0 to max_lane_offset, or across) within one solve: counted from at
        # once, the swerve onto it or back was off path and the progress skipped corners
        reach = max(self.config.path_shift.max_lead, abs(self.lane - lateral))
        self.lane = max(lateral - reach, min(lateral + reach, self.controller.lane))

    def restart(self, s: float):
        """Put the progress at s, back on the route, controller state cleared."""
        self.progress.reset(s)
        self.shift.reset()
        self.regulator.reset()
        self.corner.reset()
        self.mode.reset()
        self.controller.reset()
        self.lane, self.stepped_at = 0.0, None

    def advance(self, pose: Pose2D, dt: float) -> float:
        """Advance the progress (capped per tick) and return it."""
        limits = self.robot.limits
        cap = 2.0 * max(limits.max_vx, limits.max_vy) * max(dt, 0.0) + 0.05
        if self.controller.avoids:
            self.follow_lane(self.lateral(pose))
        return self.progress.update(pose, self.offset, cap)

    def lateral(self, pose: Pose2D) -> float:
        """Signed distance of the robot from the route at the progress (m, +left)."""
        return self.progress.lateral(pose)

    def step(
        self,
        pose: Pose2D,
        scan: ScanInput,
        avoidance: AvoidanceOut | None,
        now: float,
        dt: float,
        slow: bool,
        hold_route: bool,
        forward: bool = True,
        last: Command | None = None,
        seen_only: bool = False,
    ) -> TrackOut:
        """Return the target command; hold_route keeps the robot on the route (near stops)."""
        if self.stepped_at is not None and now - self.stepped_at > dt + 1e-3:
            self.controller.idle(now - self.stepped_at - dt)  # not driven: a pause, a hold
        self.stepped_at = now
        s = self.progress.s
        speed = speed_at(self.route, self.profile, s) if forward else 0.0
        if slow:
            speed = min(speed, self.config.speed.min_speed)
        shift = None
        if self.shifting:
            # at a corner held on the route (seen_only) the unseen points beside the body would
            # narrow the lane for nothing; elsewhere they keep it from offsets the guard refuses.
            # Obstacles known static (safety.static_enabled) keep path_shift.static_clearance
            moving = scan.moving
            seen = moving.seen_obstacles if seen_only else moving.points
            points = pose.apply(seen) if len(seen) else np.zeros((0, 2))
            still = scan.static_points
            static = pose.apply(still) if len(still) else None
            lateral = self.lateral(pose)
            held = last is not None and self.along(pose, last) < HOLD_SPEED
            shift = self.shift.update(
                s, lateral, points, scan.blocked, now, dt, hold_route, forward, held, speed, static
            )
            speed = min(speed, shift.speed_limit)
        if shift is not None and shift.slide:  # on along the route at the limited speed
            return self._slide(pose, s, dt, shift, scan, speed if speed >= HOLD_SPEED else 0.0)
        request = self.request(s, pose, speed, dt, scan)
        if self.controller.avoids:  # it passes the obstacles itself: no mode bends its command
            command = self.controller.update(request)
        else:
            command = self.mode.command(self.controller, request, avoidance)
            command = self.keep_known(pose, command, scan)
        if self.config.regulator.enabled and not self.controller.strafes:
            command = command.scaled(self.regulator.scale(command.wz, dt))
        if not math.isfinite(speed):
            speed = 0.0
        return TrackOut(command, speed, shift, dict(self.controller.debug), self.heading_error)

    @property
    def heading_error(self) -> float | None:
        """The heading error (rad) the controller's last command turns toward (None: unknown)."""
        return getattr(self.controller, 'heading_error', None)

    def request(self, s: float, pose: Pose2D, speed: float, dt: float, scan: ScanInput):
        """Return the controller's request: the scan points and those without data."""
        unseen = scan.unseen if scan.unseen is not None else np.zeros((0, 2))
        return TrackRequest(
            self.route,
            s,
            pose,
            speed,
            dt,
            self.shift_offset,
            Bias(),
            scan.points,
            unseen,
            scan.unknown,
        )

    def _slide(self, pose, s: float, dt: float, shift: ShiftOutput, scan, along: float = 0.0):
        """Forward held or limited by path shift: slide toward the offset, keep the heading."""
        command = self.slide_command(pose, shift.slide, dt, scan, along)
        speed = math.hypot(command.vx, command.vy)
        return TrackOut(command, speed, shift, dict(self.controller.debug), self.heading_error)

    def slide_command(
        self, pose: Pose2D, slide: float, dt: float, scan: ScanInput, along: float = 0.0
    ) -> Command:
        """Return a slide (m/s, +left of the route), along the route at up to along, heading."""
        # the controller on the line the robot is on gives the heading control and its own speed
        # along the route (holonomic: at most lookahead m/s): the slide never speeds the robot up
        s = self.progress.s
        request = replace(self.request(s, pose, along, dt, scan), offset=self.lateral(pose))
        own = self.controller.update(request)
        along = min(along, max(0.0, self.along(pose, own)))
        yaw = self.route.segment_yaw[self.route.segment_at(s)] - pose.yaw
        c, n = math.cos(yaw), math.sin(yaw)
        command = Command(along * c - slide * n, along * n + slide * c, own.wz)
        if (
            slide
            and scan.unknown is not None
            and not self._known(command, -n * slide, c * slide, scan)
        ):
            # never into space not known free: it waits, or turns to see it first
            return Command(along * c, along * n, own.wz)
        return command

    def keep_known(self, pose: Pose2D, command: Command, scan: ScanInput) -> Command:
        """Return command without its motion across the route into space not known free."""
        # path shift's offset is driven to by the controller itself too (strafing toward it):
        # off the route (or toward an offset) that sideways motion is gated like a slide
        if not self.shifting or scan.unknown is None:
            return command
        lateral = self.lateral(pose)
        offset = self.shift_offset
        if offset == 0.0 and abs(lateral) <= self.config.path_shift.slide_tolerance:
            return command  # on the route: tracking corrections only
        yaw = self.route.segment_yaw[self.route.segment_at(self.progress.s)] - pose.yaw
        c, n = math.cos(yaw), math.sin(yaw)
        along = command.vx * c + command.vy * n
        across = -command.vx * n + command.vy * c
        if abs(across) <= 1e-3 or self._known(command, -n * across, c * across, scan):
            return command
        return Command(along * c, along * n, command.wz)

    def _known(self, command: Command, vx: float, vy: float, scan: ScanInput) -> bool:
        """Return True when the sideways part (vx, vy) and the whole command keep to known free."""
        whole = command.speed <= 1e-6 or self.slides_known(command.vx, command.vy, scan)
        return whole and self.slides_known(vx, vy, scan)

    def slides_known(self, vx: float, vy: float, scan: ScanInput) -> bool:
        """Return True when a slide (robot frame) stops short of unseen space (phantom person)."""
        speed = math.hypot(vx, vy)
        known, lim = self.config.known_free, self.robot.limits
        room = scan.unknown.room(vx / speed, vy / speed) - known.margin
        human = self.config.safety.human_speed
        return separation_speed(room, lim.max_decel, lim.reaction_time, human) >= speed

    def held_slide(self, pose: Pose2D, dt: float, scan: ScanInput) -> Command | None:
        """Return the slide toward the committed offset for a command the guard held (or None)."""
        if not self.shifting:
            return None
        slide = self.shift.slide(self.lateral(pose))
        return self.slide_command(pose, slide, dt, scan) if slide else None

    def along(self, pose: Pose2D, command: Command) -> float:
        """Return the speed of a robot-frame command along the route at the progress (m/s)."""
        yaw = self.route.segment_yaw[self.route.segment_at(self.progress.s)] - pose.yaw
        return command.vx * math.cos(yaw) + command.vy * math.sin(yaw)

    def held_parallel(self, pose: Pose2D, target: Command) -> Command | None:
        """Return the part of a held command along the route (or None): keep the offset, go on."""
        if not (self.robot.can_strafe and self.controller.strafes):
            return None
        yaw = self.route.segment_yaw[self.route.segment_at(self.progress.s)] - pose.yaw
        c, s = math.cos(yaw), math.sin(yaw)
        along = target.vx * c + target.vy * s
        if along <= 1e-3:
            return None
        return Command(along * c, along * s, target.wz)
