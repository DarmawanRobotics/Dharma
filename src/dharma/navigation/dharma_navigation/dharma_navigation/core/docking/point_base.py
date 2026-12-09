"""Charging-point docking: refusals, transitions, calls, and taking over the robot's program."""

from __future__ import annotations

from dharma_navigation.core.docking.hooks import HookTickets
from dharma_navigation.core.docking.point_inputs import (
    CABLE_WORD,
    IDLE_WORD,
    PointInputs,
    SiteView,
)
from dharma_navigation.core.docking.point_path import corners, length
from dharma_navigation.core.docking.state import D, NavCall
from dharma_utils.math import Pose2D

BUSY_ANSWERS = {
    D.GOING: 'busy (GOING): dock_cancel first',
    D.ALIGNING: 'busy (ALIGNING): dock_cancel first',
    D.PROGRAM: 'busy (PROGRAM): dock_stop stops the charging program',
    D.DOCKED: 'docked: dock_stop first',
    D.UNDOCKING: 'undocking: wait for it',
}
ADOPTED = "the robot's charging program runs (started outside docking)"
CABLE = 'the robot charges by cable (charge_state line_charging): unplug it first'


class PointBase(HookTickets):
    """What the phases of charging-point docking share; mixed into PointDocking."""

    # ------------------------------------------------------------------ refusals

    def _dock_refusal(self, inputs: PointInputs, refusal: str) -> str:
        """Return why docking/dock is refused, the first reason in the documented order."""
        return self._busy_refusal(inputs, refusal) or self._robot_refusal(inputs)

    def _busy_refusal(self, inputs: PointInputs, refusal: str) -> str:
        """Return why no docking starts now: busy, e-stop, REMOTE, no charging point."""
        if self.state in BUSY_ANSWERS:
            return BUSY_ANSWERS[self.state]
        if inputs.estop:
            return 'e-stop engaged: release it first'
        if inputs.remote:
            return 'REMOTE mode: switch to AUTO first'
        site = inputs.site
        if refusal or site is None or site.point is None:
            return refusal or 'the active site has no charging point: mark_dock sets it'
        return ''

    def _robot_refusal(self, inputs: PointInputs) -> str:
        """Return why the robot cannot go: mapping, localization, its charge word, distance."""
        if inputs.site.mapping:
            return 'mapping runs: stop mapping first'
        why = self._pose_why(inputs)
        if why:
            return why
        if inputs.word == CABLE_WORD:
            return CABLE
        if inputs.word not in (None, IDLE_WORD):
            return f'the robot reports charge_state {inputs.word}: dock_stop first'
        return self._too_far(inputs.pose.pose, inputs.site)

    def _pose_why(self, inputs: PointInputs) -> str:
        """Return why the map pose cannot be used now, or ''."""
        loc, pose = inputs.loc, inputs.pose
        if loc is None or not loc.localized:
            detail = loc.message if loc is not None and loc.message else 'no localization/status'
            return f'not localized: {detail}'
        if pose is None:
            return 'not localized: no localization/pose'
        if pose.age > self.cp.pose_timeout_sec:
            return f'not localized: no localization/pose for {pose.age:.1f} s'
        return ''

    def _too_far(self, robot: Pose2D, site: SiteView) -> str:
        """Return why the straight legs are refused (direct navigation only), or ''."""
        cp = self.cp
        if self._planner_navigation(site) or robot.distance(site.point) <= cp.position_tolerance:
            return ''
        span = length(corners(robot, site.point, cp.staging_distance, cp.position_tolerance))
        if span <= cp.direct_max_distance:
            return ''
        return (
            f'the charging point is {span:.1f} m away: without a map docking drives straight up'
            f' to {cp.direct_max_distance:.1f} m (charging_point.direct_max_distance)'
        )

    def _planner_navigation(self, site: SiteView) -> bool:
        """Return True when the first leg uses the planner (planner, or auto with a map)."""
        navigation = self.cp.navigation
        return navigation == 'planner' or (navigation == 'auto' and site.has_map)

    def _fresh_pose(self, inputs: PointInputs) -> Pose2D | None:
        """Return the map pose when localized and recent, else None."""
        return None if self._pose_why(inputs) else inputs.pose.pose

    # ------------------------------------------------------------------ the robot's program

    def _watch_word(self, inputs: PointInputs):
        """Take over the robot's own program on a new charge word (a restart, a raw dock)."""
        word = inputs.word
        new = word is not None and (not self.word_known or word != self.last_word)
        if word is not None:
            self.word_known, self.last_word = True, word
        if not new or word == IDLE_WORD:
            return
        if word == CABLE_WORD and self.state in (D.IDLE, D.FAILED):
            return  # a cable: no program of the robot's to follow (dock refuses meanwhile)
        if self.state is D.GOING:
            self._stop_navigation()
        elif self.state is D.ALIGNING:
            self.zero_once = self.driving()
        elif self.state not in (D.IDLE, D.FAILED) or not inputs.adopt:
            return
        self._adopt(word, inputs.now)

    def _adopt(self, word: str, now: float):
        """Follow what the robot reports it does on its own."""
        self._forget_requests()
        if word == 'docking':
            self._go(D.PROGRAM, ADOPTED, now)
            self._step('wait', now)
            self.moved_on, self.error_since, self.outside = True, None, True
        elif word == 'charging':
            self._go(D.DOCKED, 'docked: charging', now)
        elif word == 'undocking':
            self._go(D.UNDOCKING, 'leaving the dock', now)
            self._undock_wait(now)
        elif word == CABLE_WORD:  # plugged in while going or aligning
            self._fail(CABLE)
        else:
            self._fail('the robot reports a charging error')

    # ------------------------------------------------------------------ calls and transitions

    def _call(self, kind: str, payload: tuple, now: float):
        """Hand out a navigation call whose answer the current step waits for."""
        self.call_ticket += 1
        self.inflight[self.call_ticket] = kind
        self.awaiting, self.call_answer, self.sent_at = self.call_ticket, None, now
        self.calls.append(NavCall(self.call_ticket, kind, payload))

    def _take_answer(self) -> tuple | None:
        """Return the awaited call's (ok, message, time) once it came, else None."""
        answer, self.call_answer = self.call_answer, None
        return answer

    def _forget_requests(self):
        """Drop the hooks and calls still awaited; their answers come too late from now on."""
        self.ticket += 1
        self.awaiting, self.call_answer, self.answer, self.pending = 0, None, None, None
        self.step, self.paused = '', ()

    def _fail(self, reason: str):
        self.zero_once = self.zero_once or self.driving()
        self._forget_requests()
        self._go(D.FAILED, reason)

    def _go(self, state: D, message: str, now: float | None = None):
        if state is not self.state:
            self.changed = True
            if now is None:
                now = self.last_now if self.last_now is not None else 0.0
            self.since = now
        self.state, self.message = state, message
        self.notes.append(f'{state.name}: {message}')

    def _step(self, step: str, now: float):
        self.step, self.step_since, self.answer = step, now, None
