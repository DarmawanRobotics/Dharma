"""The path follower as a pure state machine: Follower.tick(inputs) -> Decision."""

from __future__ import annotations

import math

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.kinematics import for_robot
from dharma_navigation.core.controllers.base import Command, PathController
from dharma_navigation.core.follower.approach import FinalApproach
from dharma_navigation.core.follower.backtrack import Backtrack, BacktrackSteps
from dharma_navigation.core.follower.command import CommandShaper
from dharma_navigation.core.follower.detour import Detour, DetourSteps
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.make_room import MakeRoom, MakeRoomSteps
from dharma_navigation.core.follower.pause import PauseReasons
from dharma_navigation.core.follower.phases import Phases
from dharma_navigation.core.follower.retreat import RetreatSteps
from dharma_navigation.core.follower.retreat_plan import Retreat
from dharma_navigation.core.follower.reverse import Reverse, ReverseSteps
from dharma_navigation.core.follower.settings import Settings
from dharma_navigation.core.follower.state import (
    DONE,
    Decision,
    FollowerState,
    Inputs,
    Report,
    StopEventKind,
    check_transition,
)
from dharma_navigation.core.follower.stops import Inspection, StopPoints
from dharma_navigation.core.follower.supervisor import Problem, Supervisor
from dharma_navigation.core.follower.tracker import Tracker
from dharma_navigation.core.path.progress import RouteProgress
from dharma_navigation.core.path.route import Route
from dharma_utils.math import Pose2D
from dharma_utils.robot import RobotProfile

S = FollowerState


class Follower(
    Phases, ReverseSteps, DetourSteps, BacktrackSteps, MakeRoomSteps, RetreatSteps, Settings
):
    """Follow a route: join it, follow it, stop at its stop points, reach its end."""

    def __init__(
        self,
        config: FollowerConfig,
        robot: RobotProfile,
        controller: PathController,
        mode_configs: dict | None = None,
    ):
        config = for_robot(config, robot)  # empty controller / avoidance_mode: from kinematics
        self.config, self.robot = config, robot
        self.controller, self.controller_name = controller, config.controller
        self.mode_configs = dict(mode_configs or {})  # mode name -> its Config (default: none)
        self.pauses = PauseReasons()
        self.supervisor = Supervisor(config)
        self.shaper = CommandShaper(robot, config.speed.smoothing, config.speed.cruise)
        self.guard = MotionGuard(
            robot, config.safety, config.blind.turn_margin_m, config.known_free
        )
        self.approach = FinalApproach(config.approach, robot.can_strafe)
        self.inspection = Inspection()
        self.tracker: Tracker | None = None
        self.stops: StopPoints | None = None
        self.state = self.phase = S.INACTIVE
        self.target, self.goal, self.timer, self.lap = 0, False, 0.0, 0
        self.forward_held = False  # this tick: an emergency holds the forward motion only
        self.reverse, self.detour, self.block_note = Reverse(), Detour(), ''
        self.backtrack, self.make_room, self.turn_wanted = Backtrack(), MakeRoom(), None
        self.heading_error, self.zero_pending = None, False  # the tracker's heading error
        self.retreat = Retreat()  # backing away from an EMERGENCY (retreat.*)
        self.message = 'no route: call navigation/set_path or navigation/load_path'
        self.events, self.debug, self.inspect = [], {}, None

    @property
    def active(self) -> bool:
        """True while a run is going on (moving, paused or blocked)."""
        return self.phase not in DONE and self.phase is not S.INACTIVE

    def set_route(self, route: Route, pose: Pose2D | None = None) -> tuple[bool, str]:
        """Take a new route; a running follower starts over on it from where the robot is."""
        was_active = self.active
        self.tracker = self._tracker(route)
        self.stops = StopPoints(route, self.config.approach)
        self.lap = 0
        self.inspection.cancel()
        if not was_active:
            self.message = f'route of {len(route)} points, {len(route.stops)} stop points'
            return True, self.message
        ok, message = self.start(pose, resume=False)
        if not ok:
            self.stop(message)
        return ok, message

    def start(self, pose: Pose2D | None, resume: bool = True) -> tuple[bool, str]:
        """Start on the route from where the robot is (resume: keep a nearby progress)."""
        if self.tracker is None:
            return False, 'no route: call navigation/set_path or navigation/load_path first'
        if pose is None:
            return False, 'robot pose unknown: is the robot localized?'
        blocking = [r for r in self.pauses.blocking_start() if r in ('estop', 'localization')]
        if blocking:
            return False, f'cannot start while {", ".join(blocking)} holds'
        self.pauses.clear_operator()
        ok, message = self._locate(pose, resume)
        if ok:
            self.supervisor.reset()
            self.zero_pending = False
        return ok, message

    def stop(self, message: str = 'stopped') -> Command:
        """End the run; returns the zero command to publish now."""
        self.inspection.cancel()
        self.reverse.end()
        self.backtrack.reset()
        self.make_room.reset()
        self.retreat.reset()
        self._finish(S.INACTIVE, message)
        self.zero_pending = False
        return self.shaper.stop()

    def pause(self):
        """Hold position, keep the progress (operator pause)."""
        self.pauses.pause()

    def resume(self) -> tuple[bool, str]:
        """Clear the operator pause and a released e-stop."""
        return self.pauses.resume()

    def on_control(self, estop: bool, remote: bool, armed: bool = True):
        """Apply control/status (armed: navigation may drive; neutral commands arm it)."""
        self.pauses.on_control(estop, remote, armed)

    def on_localization(self, localized: bool):
        """Apply localization/status."""
        self.pauses.on_localization(localized, self.config.require_localization)

    def on_battery(self, reading: float) -> str:
        """Apply a battery reading (times battery_scale, 0..1); return its problem or ''."""
        problem, critical = self.supervisor.battery_reading(reading)
        self.pauses.on_battery(critical)
        return problem

    def inspection_started(self, round_id: int, count: int, unavailable: list[str]):
        """Record the inspection calls the node made; returns events to publish."""
        if self.inspection.started(round_id, count, unavailable):
            self._event(StopEventKind.INSPECTED, self.target, self.inspection.summary())
        return self._take_events()

    def inspection_answer(self, round_id: int, name: str, ok: bool, message: str):
        """Record an inspection answer; returns events to publish."""
        if self.inspection.answer(round_id, name, ok, message):
            self._event(StopEventKind.INSPECTED, self.target, self.inspection.summary())
        return self._take_events()

    def tick(self, inputs: Inputs) -> Decision:
        """Run one control tick."""
        self.debug, self.inspect, self.forward_held, self.turn_wanted = {}, None, False, None
        inputs = inputs.static_rule(self.config.safety.static_enabled)
        self.heading_error = None
        if not self.active:
            command = self.shaper.stop() if self.zero_pending else None
            self.zero_pending = False
            return self._decision(command, self.phase, self.message)
        if self.pauses.active:
            self.backtrack.watch.reset()
            return self._hold(S.PAUSED, f'paused: {", ".join(self.pauses.names())}', False)
        check = self.supervisor.pose(inputs)
        problem = check.problem or self.supervisor.scan(inputs)
        if problem is None:
            self._watch_stuck(inputs, check.pose)
        # avoidance holds neither a standing (dwelling) nor a backing-up robot
        ups = (self.reverse, self.backtrack, self.make_room, self.retreat)
        backing = any(up.active for up in ups)
        if problem is None and self.phase is not S.DWELLING and not backing:
            required = self.tracker.needs_avoidance
            problem = self.supervisor.avoidance(inputs, required)
            if problem is Problem.EMERGENCY and self._slides_on_emergency():
                problem, self.forward_held = None, True
            elif problem is Problem.EMERGENCY and self._room_on_emergency(inputs, check.pose):
                problem = None  # backing up to make room for the turn it was making
        if self._retreat_on_emergency(problem, inputs, check.pose):
            problem = None  # backing away from what holds it (retreat.*, after make room)
        if problem is not None:
            counts = problem in (Problem.EMERGENCY, Problem.SCAN_BLIND)
            message = f'{problem.name}: {problem.value}{self.retreat.note}'
            return self._hold(None, message, counts, inputs.dt, check.pose)
        return self._move(inputs, check.pose)

    def _move(self, inputs: Inputs, pose: Pose2D) -> Decision:
        step = {
            S.FOLLOWING: self._following,
            S.APPROACHING: self._approaching,
            S.JOINING: self._joining,
            S.DWELLING: self._dwelling,
        }[self.phase]
        making_room = self.make_room.active or self.retreat.active  # neither turns nor smooths
        if making_room:
            step = self._retreating if self.retreat.active else self._making_room
        target, message = step(inputs, pose)
        if not self.active:
            self.zero_pending = False
            return self._decision(self.shaper.stop(), self.phase, message, pose)
        target = self._pivot(target or Command())
        guarded = self._guard(target, inputs, pose)
        if self.forward_held:
            guarded = self._hold_forward(guarded.command, inputs)
            message = (
                f'{Problem.EMERGENCY.name}: {Problem.EMERGENCY.value}, forward held | {message}'
            )
        if not making_room and self._watch_turn(target, guarded, inputs, pose):
            return self._decision(self.shaper.stop(), self.phase, self._room_message(), pose)
        smooth = self.phase is S.FOLLOWING and not making_room
        if self.retreat.active:  # cut along its own direction: no ramp per axis bends it
            command = self._retreat_shape(target, guarded.command)
        else:
            command = self.shaper.shape(guarded.command, inputs.dt, smooth)
        if guarded.stalled:
            message = f'{message} | waiting for an obstacle {guarded.clearance:.2f} m ahead'
        counts = self.phase is not S.DWELLING
        blocked = self.supervisor.blocked(pose, counts, inputs.dt)
        if blocked and self.block_note:
            message = f'{self.block_note} | {message}'
        elif not blocked:
            self.block_note = ''
        self.debug['pose'] = pose
        return self._decision(command, S.BLOCKED if blocked else self.phase, message, pose)

    def _hold(self, state, message: str, counts: bool, dt: float = 0.0, pose=None) -> Decision:
        """Publish zero this tick; held by a problem the standing time counts (BLOCKED)."""
        self.detour.end()
        blocked = self.supervisor.blocked(pose, counts, dt)
        if state is None:
            state = S.BLOCKED if blocked else self.phase
        return self._decision(self.shaper.stop(), state, message)

    def _decision(self, command, state: FollowerState, message: str, pose=None) -> Decision:
        if state is not self.state:
            check_transition(self.state, state)
            self.state = state
        self.message = message
        return Decision(command, self._report(pose), self._take_events(), self.inspect, self.debug)

    def _report(self, pose: Pose2D | None) -> Report:
        reasons = self.pauses.names()
        if self.tracker is None:
            return Report(self.state, self.message, reasons)
        progress = self.tracker.progress
        lateral = self.tracker.lateral(pose) if pose is not None else 0.0
        count = len(self.tracker.route)
        return Report(
            self.state, self.message, reasons, progress.index, count, progress.remaining, lateral
        )

    def _locate(self, pose: Pose2D, resume: bool) -> tuple[bool, str]:
        tracker, cfg = self.tracker, self.config
        if resume and self.active and abs(tracker.lateral(pose)) <= cfg.safety.off_path_slow:
            return True, 'resumed where it was'
        s = RouteProgress(tracker.route).locate(pose)
        foot = tracker.route.point_at(s)
        distance = math.hypot(foot[0] - pose.x, foot[1] - pose.y)
        reach = max(cfg.join.max_distance, cfg.safety.off_path_slow)
        if distance > reach:
            return False, f'robot is {distance:.1f} m from the route (limit {reach:.1f} m)'
        self._restart(s)
        if distance <= cfg.safety.off_path_slow:
            return True, f'on the route at point {tracker.progress.index}'
        self.target, self.timer = tracker.route.index_at(s), 0.0
        self.approach.reset()
        self._set_phase(S.JOINING)
        return True, f'joining the route at point {self.target}, {distance:.1f} m away'

    def _restart(self, s: float):
        self.reverse.end()
        self.detour.end()
        self.backtrack.reset()
        self.make_room.reset()
        self.tracker.restart(s)
        self._retreat_anew()  # its attempts stay where they were made (a replan)
        self.stops.reset(s)
        self.inspection.cancel()
        self.supervisor.reset()
        self._set_phase(S.FOLLOWING)

    def _set_phase(self, phase: FollowerState):
        self.phase = phase

    def _finish(self, state: FollowerState, message: str = ''):
        self.phase = state
        self.detour.end()
        self.zero_pending = True
        if message:
            self.message = message

    def _take_events(self):
        events, self.events = self.events, []
        return events
