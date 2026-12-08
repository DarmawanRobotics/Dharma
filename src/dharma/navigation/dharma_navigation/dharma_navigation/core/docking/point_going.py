"""GOING: the planner to the staging pose (a site with a map), then straight onto the point."""

from __future__ import annotations

from dharma_navigation.core.docking.point_inputs import PointInputs
from dharma_navigation.core.docking.point_path import corners, legs, same_goal, staging
from dharma_navigation.core.docking.state import D, NavCall
from dharma_navigation.core.follower.state import HALTED, MOVING, FollowerState
from dharma_navigation.core.planning.session import ACTIVE, PlannerState
from dharma_utils.math import Pose2D

F, P = FollowerState, PlannerState
RUNNING = MOVING | HALTED  # the follower drives (or holds) the path it was given
ENDED = frozenset({F.FAILED, F.OFF_PATH})
PLANNER_STEPS = ('go_to', 'planner')  # the planner drives: cancel it when docking stops


class GoingPhase:
    """Mixin of PointDocking: navigation drives to the charging point; docking sends nothing."""

    def _start_going(self, inputs: PointInputs):
        """Hand the first leg to navigation; an active planner goal is cancelled first."""
        cp, now, pose = self.cp, inputs.now, inputs.pose.pose
        far = pose.distance(self.point) > cp.staging_distance + cp.position_tolerance
        if self.planner_leg and far:
            self.goal = staging(self.point, cp.staging_distance)
            self._step('go_to', now)
            self._call('go_to', (self.goal.x, self.goal.y, self.goal.yaw), now)
            return
        self.planner_leg = False
        planner = inputs.planner
        if planner is not None and planner.state in ACTIVE:
            self._step('clear', now)
            self._call('cancel_plan', (), now)
            return
        self._final_leg(pose, now)

    def _final_leg(self, pose: Pose2D, now: float):
        """Give the follower the straight legs onto the point (through the staging pose)."""
        cp = self.cp
        if self.planner_leg:  # the planner brought the robot behind the point
            xy = [(pose.x, pose.y), (self.point.x, self.point.y)]
        else:
            xy = corners(pose, self.point, cp.staging_distance, cp.position_tolerance)
        self.path, self.started = legs(xy, self.point.yaw), False
        self._step('path', now)
        self._call('set_path', tuple(self.path), now)

    def _stop_navigation(self):
        """Stop the follower (and the planner while it drives); nothing waits for the answers."""
        self.calls.append(NavCall(0, 'stop'))
        if self.step in PLANNER_STEPS:
            self.calls.append(NavCall(0, 'cancel_plan'))

    def _going(self, inputs: PointInputs):
        """Run one tick of GOING."""
        why = self._going_abort(inputs)
        if why:
            self._stop_navigation()
            self._fail(why)
            return
        getattr(self, f'_going_{self.step}')(inputs)
        if self.state is D.GOING:
            self._going_message(inputs)

    def _going_abort(self, inputs: PointInputs) -> str:
        """Return why going stops whatever the step (navigation is stopped), or ''."""
        limit = self.cp.going_timeout_sec
        if inputs.estop:
            return 'e-stop engaged'
        if inputs.remote:
            return 'operator took over (REMOTE)'
        if inputs.now - self.since > limit:
            return f'going took longer than {limit:.0f} s'
        if inputs.site is None or inputs.site.name != self.site:
            return 'the site changed'
        return ''

    def _going_message(self, inputs: PointInputs):
        nav = inputs.nav
        self.paused = nav.pauses if nav is not None and self.step == 'follow' else ()
        pose = self._fresh_pose(inputs)
        message = 'going to the charging point'
        if pose is not None:
            message += f': {pose.distance(self.point):.1f} m'
        if self.paused:
            message += f' (paused: {", ".join(self.paused)})'
        self.message = message

    def _failed_call(self, what: str) -> tuple | None:
        """Return the awaited answer when it is a success; fail (stopping) on a refusal."""
        answer = self._take_answer()
        if answer is not None and not answer[0]:
            self._stop_navigation()
            self._fail(f'{what}: {answer[1] or "no reason given"}')
            return None
        return answer

    # ------------------------------------------------------------------ the planner leg

    def _going_go_to(self, inputs: PointInputs):
        answer = self._failed_call('planner')
        if answer is not None:
            self._step('planner', inputs.now)
            self.answered_at = answer[2]

    def _going_planner(self, inputs: PointInputs):
        view = inputs.planner
        if view is None or view.received <= self.answered_at:
            return  # nothing sent after the planner took the goal yet
        if view.state is P.IDLE:
            self._fail(f'planner: {view.message or "idle (restarted?)"}')
        elif not same_goal(view.goal, self.goal):
            self._fail('the planner was given another goal')
        elif view.state is P.ARRIVED:
            self._step('between', inputs.now)
        elif view.state in (P.FAILED, P.CANCELLED):
            self._fail(f'planner: {view.message or view.state.name.lower()}')

    def _going_between(self, inputs: PointInputs):
        if inputs.now - self.step_since >= self.cp.settle_sec:
            self._leg_from_here(inputs)

    # ------------------------------------------------------------------ the straight legs

    def _going_clear(self, inputs: PointInputs):
        if self._take_answer() is not None:  # cancelled or not, the planner is out of the way
            self._step('cleared', inputs.now)

    def _going_cleared(self, inputs: PointInputs):
        if inputs.now - self.step_since >= self.cp.settle_sec:
            self._leg_from_here(inputs)

    def _leg_from_here(self, inputs: PointInputs):
        """Arrive when already there, else give the follower the legs from the current pose."""
        pose = self._fresh_pose(inputs)
        if pose is None:
            self._stop_navigation()
            self._fail(self._pose_why(inputs))
        elif pose.distance(self.point) <= self.cp.position_tolerance:
            self._arrive(inputs)
        else:
            self._final_leg(pose, inputs.now)

    def _going_path(self, inputs: PointInputs):
        if self._failed_call('navigation') is not None:
            self._step('start', inputs.now)
            self._call('start', (), inputs.now)

    def _going_start(self, inputs: PointInputs):
        answer = self._failed_call('navigation')
        if answer is not None:
            self._step('follow', inputs.now)
            self.answered_at = answer[2]

    def _going_follow(self, inputs: PointInputs):
        cp, nav, now = self.cp, inputs.nav, inputs.now
        fresh = nav is not None and nav.received > self.answered_at
        ours = fresh and nav.count == len(self.path)
        if not self.started:
            if ours and nav.state in RUNNING:
                self.started = True
            elif ours and nav.state is F.GOAL_REACHED and self._near(inputs):
                self._arrive(inputs)  # a short leg, ended between two ticks
            elif now - self.answered_at > cp.call_timeout_sec:
                detail = nav.message if nav is not None else 'no navigation/status'
                self._stop_navigation()
                self._fail(f'navigation did not start: {detail}')
            return
        if not fresh:
            silent = now - (nav.received if nav is not None else self.answered_at)
            if silent > cp.call_timeout_sec:
                self._stop_navigation()
                self._fail(f'no navigation/status for {silent:.0f} s')
        elif not ours:
            self._fail('navigation was given another route')
        elif nav.state is F.GOAL_REACHED:
            self._arrive(inputs)
        elif nav.state in ENDED:
            self._fail(f'navigation: {nav.message or nav.state.name.lower()}')
        elif nav.state is F.INACTIVE:
            self._fail('navigation was stopped')

    def _near(self, inputs: PointInputs) -> bool:
        pose = self._fresh_pose(inputs)
        return pose is not None and pose.distance(self.point) <= self.cp.position_tolerance

    def _arrive(self, inputs: PointInputs):
        """Navigation ended: align when close enough to the point, else fail."""
        pose = self._fresh_pose(inputs)
        tolerance = self.cp.position_tolerance
        if pose is None:
            self._fail(self._pose_why(inputs))
            return
        distance = pose.distance(self.point)
        if distance <= tolerance:
            self._align(inputs.now)
            return
        self._fail(
            f'navigation ended {distance:.2f} m from the charging point'
            f' (position_tolerance {tolerance:.2f} m)'
        )
