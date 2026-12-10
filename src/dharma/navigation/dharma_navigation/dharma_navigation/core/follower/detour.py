"""Detours: turn in place toward a gap and drive through it when sliding does not get on."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from dharma_navigation.core.config.shift import DetourConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.state import Inputs
from dharma_navigation.core.shift.corridor import Corridor
from dharma_utils.math import Pose2D, angle_diff, clamp_abs
from dharma_utils.safety import protective_distance, stopping_distance, turn_fits

TIE_M = 0.05  # runs this close in progress: the smaller turn wins
NO_TURN = math.radians(2.0)  # a smaller turn needs no rotation room
TURN_DONE = math.radians(3.0)  # TURN ends within this of the heading
MOVED_M, MOVED_RAD = 0.004, 0.004  # per tick: the robot moves
DONE_M = 0.03
TIMEOUT_FACTOR, TIMEOUT_EXTRA_SEC = 2.0, 5.0  # timeout: factor x planned time + extra


@dataclass(frozen=True)
class DetourPlan:
    """One straight run: its heading (map frame), length and progress along the route."""

    heading: float
    length: float
    progress: float
    turn: float  # rad, from the robot's yaw when planned
    angle: float  # rad, from the route direction
    room_first: bool = False  # the turn has no room yet: make room backs up first


@dataclass
class Detour:
    """The run going on, if any, and the time standing since the last one."""

    plan: DetourPlan | None = None
    start: Pose2D | None = None
    last: Pose2D | None = None
    turning: bool = False
    seconds: float = 0.0
    held: float = 0.0
    trail: deque = field(default_factory=deque)  # (time, pose) while following, after_sec

    @property
    def active(self) -> bool:
        """True while turning or driving a run."""
        return self.plan is not None

    def begin(self, plan: DetourPlan, pose: Pose2D):
        """Start the run of plan from pose."""
        self.plan, self.start, self.last = plan, pose, pose
        self.turning, self.seconds, self.held = True, 0.0, 0.0
        self.trail.clear()

    def end(self):
        """Stop the run (following goes on); the next one only after standing again."""
        self.plan = self.start = self.last = None
        self.turning = False
        self.trail.clear()

    def stuck(self, now: float, pose: Pose2D, config: DetourConfig) -> bool:
        """Return True when the robot was slower than stuck_speed (turned less) for after_sec."""
        seconds, trail = config.after_sec, self.trail
        trail.append((now, pose))
        while len(trail) > 1 and now - trail[1][0] >= seconds:
            trail.popleft()
        then, old = trail[0]
        if now - then < seconds - 1e-9:
            return False
        moved = math.hypot(pose.x - old.x, pose.y - old.y)
        turned = abs(angle_diff(pose.yaw, old.yaw)) < math.radians(config.stuck_turn_deg)
        return moved < config.stuck_speed * seconds and turned

    def travelled(self, pose: Pose2D) -> float:
        """Return how far the robot moved along the run's heading (m)."""
        dx, dy = pose.x - self.start.x, pose.y - self.start.y
        return dx * math.cos(self.plan.heading) + dy * math.sin(self.plan.heading)

    def moved(self, pose: Pose2D) -> bool:
        """Return True when the robot moved or turned since the last tick (and remember it)."""
        last, self.last = self.last, pose
        step = math.hypot(pose.x - last.x, pose.y - last.y)
        return step > MOVED_M or abs(angle_diff(pose.yaw, last.yaw)) > MOVED_RAD


class DetourPlanner:
    """Choose the straight run that takes the robot furthest along the route."""

    def __init__(self, guard: MotionGuard, yaw_margin: float):
        self.guard = guard
        self.footprint = guard.robot.footprint
        self.yaw_margin = yaw_margin

    def plan(
        self,
        config: DetourConfig,
        corridor: Corridor,
        route_yaw: float,
        s: float,
        lateral: float,
        pose: Pose2D,
        points: np.ndarray,
        limit: float,
        room_first: bool = False,
        static: np.ndarray | None = None,
    ) -> DetourPlan | None:
        """Return the best run from pose, or None (room_first: also runs make room turns for)."""
        # static: obstacle points known static (robot frame), kept with the guard's static
        # margins and no person allowance; points: the others
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        static = np.zeros((0, 2)) if static is None else np.asarray(static, float).reshape(-1, 2)
        limits, safety = self.guard.robot.limits, self.guard.config
        stop = protective_distance(
            config.speed, limits.max_decel, limits.reaction_time, safety.human_speed
        )
        stop_static = stopping_distance(config.speed, limits.max_decel, limits.reaction_time)
        best = later = None  # later: the best run whose turn needs room made first
        step = config.angle_step_deg
        angles = np.arange(-config.max_angle_deg, config.max_angle_deg + 1e-9, step)
        for angle in np.radians(angles):
            run = (route_yaw, s, lateral, pose, points, limit, float(angle), stop)
            plan = self._run(config, corridor, *run, static, stop_static)
            if plan is not None and not plan.room_first and _better(plan, best):
                best = plan
            elif plan is not None and room_first and plan.room_first and _better(plan, later):
                later = plan
        return later if best is None else best

    def _run(
        self,
        config: DetourConfig,
        corridor: Corridor,
        route_yaw: float,
        s: float,
        lateral: float,
        pose: Pose2D,
        points: np.ndarray,
        limit: float,
        angle: float,
        stop: float,
        static: np.ndarray,
        stop_static: float,
    ) -> DetourPlan | None:
        """Return the run at angle off the route direction, or None when it does not qualify."""
        safety = self.guard.config
        heading = route_yaw + angle
        turn = angle_diff(heading, pose.yaw)
        room_first = not self._can_turn(np.vstack((points, static)), turn)
        c, s_ = math.cos(turn), math.sin(turn)
        rotation = np.array([[c, -s_], [s_, c]])
        body, band = self.guard.free(1.0, 0.0, points @ rotation)
        free = min(body - safety.stop_margin, band - safety.pass_margin) - stop
        if len(static):
            body, band = self.guard.static_free(1.0, 0.0, static @ rotation)
            free_static = min(body - safety.stop_margin, band - safety.static_pass_margin)
            free = min(free, free_static - stop_static)
        length = min(free, config.length, self._side_room(angle, lateral, limit))
        if length <= DONE_M:
            return None
        end = np.array(
            [[pose.x + length * math.cos(heading), pose.y + length * math.sin(heading)]]
        )
        s_end, d_end = corridor.coordinates(s, end)
        if not len(s_end) or abs(float(d_end[0])) > limit + 1e-6:
            return None
        progress = float(s_end[0]) - s
        if progress < config.min_progress:
            return None
        return DetourPlan(heading, length, progress, turn, angle, room_first)

    def _can_turn(self, points: np.ndarray, turn: float) -> bool:
        if abs(turn) < NO_TURN or not len(points):
            return True
        # at the slowest rate (kp * error slows the end of the turn): the widest creep
        limits = self.guard.robot.limits
        return turn_fits(self.footprint, points, turn, limits, self.yaw_margin)

    @staticmethod
    def _side_room(angle: float, lateral: float, limit: float) -> float:
        """Return how far a run at angle off the route goes before it is limit from the route."""
        side = math.sin(angle)
        if abs(side) < 1e-6:
            return math.inf
        return (limit - lateral) / side if side > 0.0 else (limit + lateral) / -side


class DetourSteps:
    """Follower steps of a detour (a mixin of Follower, like Phases)."""

    def _detour_step(self, inputs: Inputs, pose: Pose2D, s: float, lateral: float, hold: bool):
        """Run or start a detour; return (command, message) while one goes on, else None."""
        cfg, detour, tracker = self.config.detour, self.detour, self.tracker
        if not detour.active:
            if hold or not cfg.enabled:  # near a stop point the robot waits on the route
                detour.trail.clear()
                return None
            if not detour.stuck(inputs.now, pose, cfg):
                return None
            detour.trail.clear()  # planned again only after_sec later
            planner = DetourPlanner(self.guard, math.radians(self.config.safety.yaw_margin_deg))
            route = tracker.route
            moving, static = self.guard.split(inputs.scan)
            plan = planner.plan(
                cfg,
                tracker.shift.corridor,
                float(route.segment_yaw[route.segment_at(s)]),
                s,
                lateral,
                pose,
                moving.guard_points,
                self._detour_limit(static),
                self.config.make_room.enabled,
                static,
            )
            if plan is None:
                return None
            detour.begin(plan, pose)
        return self._detouring(inputs, pose, s, lateral)

    def _detouring(self, inputs: Inputs, pose: Pose2D, s: float, lateral: float):
        """Turn onto the run's heading, then drive it; None once it ended."""
        detour, plan, shift = self.detour, self.detour.plan, self.tracker.shift
        shift.offset = shift.target = lateral  # following goes on from here (no off-path)
        shift.return_since = None
        detour.seconds += inputs.dt
        detour.held = 0.0 if detour.moved(pose) else detour.held + inputs.dt
        travelled = detour.travelled(pose)
        cfg = self.config.detour
        planned = abs(plan.turn) / cfg.max_yaw_rate + plan.length / cfg.speed
        timeout = TIMEOUT_FACTOR * planned + TIMEOUT_EXTRA_SEC
        done = travelled >= plan.length - DONE_M or detour.seconds > timeout
        if done or detour.held > cfg.held_sec or self._way_open(inputs, pose, s, lateral):
            detour.end()
            shift.beyond(lateral)  # path shift goes on from there, its offsets reach it
            return None
        error = angle_diff(plan.heading, pose.yaw)
        wz = clamp_abs(cfg.kp_yaw * error, cfg.max_yaw_rate)
        angle = f'{math.degrees(plan.angle):+.0f} deg'
        if detour.turning and abs(error) > TURN_DONE:
            self.turn_wanted = error
            return Command(0.0, 0.0, wz), f'detour: turning to {angle} off the route, toward a gap'
        detour.turning = False
        message = f'detour: {plan.length - travelled:.1f} m on at {angle} off the route'
        return Command(cfg.speed, 0.0, wz), message

    def _detour_limit(self, static: np.ndarray | None) -> float:
        """Return how far from the route (m) a run may end: path shift's furthest offset."""
        # with obstacles known static in view, as far as path_shift.static_max_offset
        shift = self.config.path_shift
        limit = max(shift.max_offset, shift.search_offset)
        if static is not None and len(static):
            limit = max(limit, shift.static_max_offset)
        return limit

    def _way_open(self, inputs: Inputs, pose: Pose2D, s: float, lateral: float) -> bool:
        """Return True when nothing is ahead along the route on the robot's line any more."""
        scan, shift = inputs.scan, self.tracker.shift
        moving = scan.moving.points
        points = pose.apply(moving) if len(moving) else np.zeros((0, 2))
        still = scan.static_points
        static = pose.apply(still) if len(still) else None
        s_pts, d_pts, clr, _ = shift.obstacles(s, points, static)
        free = shift.corridor.free_distances(
            s_pts, d_pts, s, [lateral], passing=True, clearance=clr
        )
        return not scan.blocked and bool(np.isinf(free[0]))


def _better(plan: DetourPlan, best: DetourPlan | None) -> bool:
    """Return True when plan goes further along the route, or as far with a smaller turn."""
    if best is None or plan.progress > best.progress + TIE_M:
        return True
    return plan.progress > best.progress - TIE_M and abs(plan.turn) < abs(best.turn)
