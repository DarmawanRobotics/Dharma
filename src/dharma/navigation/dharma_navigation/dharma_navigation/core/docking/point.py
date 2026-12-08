"""PointDocking.tick(inputs) -> DockDecision: docking at a site's charging point, without ROS."""

from __future__ import annotations

import math

from dharma_navigation.core.config.docking import DockingConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.docking.control import DockLimits
from dharma_navigation.core.docking.point_align import AlignPhase
from dharma_navigation.core.docking.point_base import PointBase
from dharma_navigation.core.docking.point_charge import ChargePhases
from dharma_navigation.core.docking.point_going import GoingPhase
from dharma_navigation.core.docking.point_inputs import PointInputs
from dharma_navigation.core.docking.point_path import point_errors
from dharma_navigation.core.docking.state import (
    CHARGING_POINT,
    NO_ERRORS,
    D,
    DockDecision,
    DockReport,
    NavCall,
    StallWatch,
    Stopwatch,
)
from dharma_navigation.core.planning.session import ACTIVE
from dharma_utils.math import Pose2D

CANCEL_REFUSALS = {
    D.PROGRAM: "the robot's charging program runs: dock_stop stops it",
    D.DOCKED: 'docked: dock_stop leaves the dock',
    D.UNDOCKING: 'the robot leaves the dock: wait for it',
}
UNDO = {'start': 'stop', 'go_to': 'cancel_plan'}  # a late success that must not drive on


class PointDocking(GoingPhase, AlignPhase, ChargePhases, PointBase):
    """Drive to the site's charging point, turn to its heading, let the robot charge itself."""

    def __init__(self, config: DockingConfig, limits: DockLimits):
        self.limits = limits
        self.state, self.message, self.step = D.IDLE, 'idle', ''
        self.ticket = self.call_ticket = self.awaiting = 0  # hooks; calls; the call awaited
        self.pending = None  # HookRequest still to hand out
        self.call_answer: tuple | None = None  # (ok, message, monotonic time) of the awaited call
        self.calls: list[NavCall] = []  # navigation calls still to hand out
        self.inflight: dict[int, str] = {}  # ticket -> kind of every call not answered yet
        self.point: Pose2D | None = None  # the charging point (map), captured on docking/dock
        self.goal: Pose2D | None = None  # the planner's goal (the staging pose)
        self.site, self.planner_leg, self.started = '', False, False
        self.path: list = []  # the straight legs handed to the follower
        self.since = self.step_since = self.sent_at = 0.0  # monotonic s
        self.answered_at = -math.inf
        self.clock, self.align_clock = Stopwatch(), Stopwatch()
        self.anchor: Pose2D | None = None  # where backing away started
        self.last_now: float | None = None
        self.word_known, self.last_word = False, ''
        self.moved_on, self.outside = False, False  # a charge word seen; adopted program
        self.error_since: float | None = None
        self.zero_once = self.changed = False
        self.notes: list[str] = []
        self.paused: tuple[str, ...] = ()
        self.configure(config)

    def configure(self, config: DockingConfig):
        """Apply new parameters (docking in progress goes on with them)."""
        self.config, self.cp = config, config.charging_point
        s = config.supervision
        yaw = math.radians(s.stall_yaw_deg)
        self.stall = StallWatch(s.stall_timeout_sec, s.stall_distance, yaw)

    def driving(self) -> bool:
        """Return True while docking commands the robot itself (the turn, the back-off)."""
        return (self.state, self.step) in ((D.ALIGNING, 'turn'), (D.UNDOCKING, 'reverse'))

    def resting(self) -> bool:
        """Return True when idle or failed: another docking may start."""
        return self.state in (D.IDLE, D.FAILED)

    # ------------------------------------------------------------------ requests

    def dock(self, inputs: PointInputs, refusal: str = '') -> tuple[bool, str]:
        """Start docking at the site's charging point; refusal: why there is none to dock at."""
        why = self._dock_refusal(inputs, refusal)
        if why:
            return False, why
        site, pose, now = inputs.site, inputs.pose.pose, inputs.now
        self._forget_requests()
        self.inflight.clear()  # answers of an older docking are ignored, not undone
        self.site, self.point, self.goal = site.name, site.point, None
        self.planner_leg, self.started, self.outside = self._planner_navigation(site), False, False
        distance = pose.distance(site.point)
        if distance <= self.cp.position_tolerance:
            self.calls.append(NavCall(0, 'stop'))  # navigation must be silent for the turn
            if inputs.planner is not None and inputs.planner.state in ACTIVE:
                self.calls.append(NavCall(0, 'cancel_plan'))
            self._align(now)
            return True, 'docking started: aligning at the charging point'
        self._go(D.GOING, f'going to the charging point: {distance:.1f} m', now)
        self._start_going(inputs)
        return True, f'docking started: going to the charging point ({distance:.1f} m)'

    def undock(self, inputs: PointInputs) -> tuple[bool, str]:
        """Stop the charge, wait for the robot's program to leave the dock (e-stop or not)."""
        # Not refused on the e-stop: the robot's own program moves it, and the stop_charge hooks
        # are what ends that program; Dharma's own back-off (undock_distance) fails on it.
        if self.state in (D.GOING, D.ALIGNING):
            return False, 'docking drives to the charging point: dock_cancel stops it'
        if self.state is D.UNDOCKING:
            return False, 'undocking already'
        self._forget_requests()
        self._go(D.UNDOCKING, 'leaving the dock', inputs.now)
        if self._has('stop_charge'):
            self._request('stop_charge')
            self.message = 'leaving the dock: stopping the charge'
        elif inputs.word is None:
            self._leave(inputs.now)  # nothing to stop and nothing that reports leaving (M20)
        else:
            self._undock_wait(inputs.now)
        return True, 'undocked' if self.state is D.IDLE else 'undocking started'

    def cancel(self, reason: str = 'cancelled') -> tuple[bool, str]:
        """Stop going or aligning; the robot's own program is never interrupted from here."""
        refusal = CANCEL_REFUSALS.get(self.state)
        if refusal and not self.driving():
            return False, refusal
        if self.state is D.GOING:
            self._stop_navigation()
        elif self.resting():
            reason = 'cancelled'
        self.zero_once = self.driving()
        self._forget_requests()
        self._go(D.IDLE, reason)
        return True, reason

    def reset(self):
        """Forget a failure (the other docking starts); nothing is sent."""
        if self.state is D.FAILED:
            self._go(D.IDLE, 'idle')

    def internal_error(self, error: str):
        """Fail after an exception (one zero if turning); the charge word is taken anew."""
        if self.state is D.GOING:
            self._stop_navigation()
        self._fail(f'internal error: {error}')
        self.word_known = False  # the robot's own program, if it runs, is followed again

    def on_call(self, ticket: int, ok: bool, message: str, at: float) -> bool:
        """Take the answer of a navigation call; a late one that started something is undone."""
        kind = self.inflight.pop(ticket, None)
        if kind is None:
            return False
        if ticket == self.awaiting:
            self.awaiting, self.call_answer = 0, (bool(ok), message, at)
            return True
        if ok and kind in UNDO:
            self.calls.append(NavCall(0, UNDO[kind]))
        return False

    # ------------------------------------------------------------------ the tick

    def tick(self, inputs: PointInputs) -> DockDecision:
        """Run one tick."""
        now = inputs.now
        dt = 0.0 if self.last_now is None else min(max(now - self.last_now, 0.0), 0.5)
        self.last_now = now
        self._watch_word(inputs)
        command = None
        if self.state is D.GOING:
            self._going(inputs)
        elif self.state is D.ALIGNING:
            command = self._aligning(inputs, dt)
        elif self.state in (D.PROGRAM, D.DOCKED, D.UNDOCKING):
            command = self._on_dock(inputs, dt)
        if command is None and self.zero_once:
            command = Command()
        self.zero_once = False
        hooks, self.pending = self.pending, None
        calls, self.calls = tuple(self.calls), []
        goal = self.point if self.state in (D.GOING, D.ALIGNING) else None
        report = self._report(inputs)
        notes = tuple(self.notes)
        decision = DockDecision(command, report, hooks, goal, self.changed, notes, calls)
        self.changed, self.notes = False, []
        return decision

    def _report(self, inputs: PointInputs) -> DockReport:
        pose = self._fresh_pose(inputs)
        errors = NO_ERRORS
        if pose is not None and self.point is not None and not self.resting():
            errors = point_errors(pose, self.point)
        word = inputs.word  # a driver that reports charge_state decides; else the battery
        charging = word == 'charging' if word is not None else bool(inputs.charging)
        paused = self.paused if self.driving() or self.state is D.GOING else ()
        return DockReport(
            self.state, self.message, paused, False, math.inf, errors, 0, charging,
            CHARGING_POINT, word or '',
        )  # fmt: skip
