"""The moving phases of the follower: following, joining, final approach and dwelling."""

from __future__ import annotations

import math

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.pivot import pivot_rate
from dharma_navigation.core.follower.state import FollowerState, Inputs, StopEvent
from dharma_navigation.core.follower.state import StopEventKind as Ev
from dharma_navigation.core.follower.stops import StopCheck
from dharma_utils.math import Pose2D, angle_diff

S = FollowerState
JOIN_YAW = math.radians(20.0)


def blind_scan(scan) -> bool:
    """Return True when the safety scan has directions without data."""
    return scan is not None and scan.unseen is not None and len(scan.unseen) > 0


class Phases:
    """Phase steps of Follower; each returns (target command or None, message)."""

    def _following(self, inputs: Inputs, pose: Pose2D):
        tracker, route = self.tracker, self.tracker.route
        s = tracker.advance(pose, inputs.dt)
        lateral = tracker.lateral(pose)
        slow, off = self.supervisor.off_path(max(0.0, abs(lateral - tracker.offset)))
        if off:
            self._finish(S.OFF_PATH)
            return None, f'{abs(lateral):.2f} m from the route: check the robot, start again'
        check = self.stops.check(s, pose, lateral)
        if check is StopCheck.SKIP:
            self._event(Ev.SKIPPED, self.stops.next, 'passed without reaching it')
            self.stops.advance()
        elif check is StopCheck.APPROACH:
            self._enter_approach(self.stops.next, goal=False)
            return Command(), f'stop point {self.target}'
        end = route.xy[-1]
        near = self.config.approach.radius
        if tracker.progress.remaining <= near and math.hypot(*(end - (pose.x, pose.y))) <= near:
            return self._route_end()
        window = near + self.robot.footprint.front + self.config.path_shift.look_ahead
        corner = self._near_corner(inputs, pose, s)
        hold = self.stops.ahead(s) <= window or corner
        detour = self._detour_step(inputs, pose, s, lateral, hold)
        if detour is not None:
            return detour
        # an emergency: path shift slides only; a controller that avoids itself plans on at the
        # route's speed (given none, NeuPAN held still) and _hold_forward cuts its forward part
        avoider = tracker.controller.avoids and not tracker.shifting
        forward, last = not self.forward_held or avoider, self.shaper.last
        scan = inputs.scan  # near a corner path shift takes only the seen sectors for obstacles
        out = tracker.step(
            pose, scan, inputs.avoidance, inputs.now, inputs.dt, slow, hold, forward, last, corner
        )
        self.heading_error = out.heading_error  # a turn in place of its own is raised toward it
        self.debug.update(out.debug, offset=tracker.offset)
        shift = tracker.shift if tracker.shifting else None
        search = ' searching' if shift is not None and shift.searching else ''
        search += ' past static' if shift is not None and shift.wide else ''
        offset = f'offset {tracker.offset:+.2f} m{search} | ' if tracker.shifting else ''
        message = (
            f'lap {self.lap} | {self.controller_name} | {offset}speed {out.speed:.2f} m/s'
            f' | next stop {self.stops.next}'
        )
        return self._corner_step(inputs, pose, s, out), message

    def _turns_at_corners(self, inputs: Inputs) -> bool:
        # with directions the scan has no data for, an omni robot that strafes stops at every
        # corner and turns in place there, so the side that leads its translation never enters
        # one (owner decision 2026-12-07, option b); path shift keeps it on the route meanwhile
        strafes = self.robot.can_strafe and self.tracker.controller.strafes
        return strafes and blind_scan(inputs.scan)

    def _corner_reach(self) -> float:
        cfg = self.tracker.controller.config
        return max(getattr(cfg, 'lookahead', 0.6), getattr(cfg, 'heading_lookahead', 0.6)) + 0.1

    def _near_corner(self, inputs: Inputs, pose: Pose2D, s: float) -> bool:
        if not self._turns_at_corners(inputs):
            self.tracker.corner.reset()
            return False
        return self.tracker.corner.near(self.tracker.route, s, pose.yaw, self._corner_reach())

    def _corner_step(self, inputs: Inputs, pose: Pose2D, s: float, out) -> Command:
        if not self._turns_at_corners(inputs):
            return out.command
        corner, route, reach = self.tracker.corner, self.tracker.route, self._corner_reach()
        # no faster than the tracker allowed: reactive avoidance scales only out.command
        speed = min(out.speed, out.command.speed)
        command = corner.step(route, s, pose, out.command, speed, reach)
        if corner.after is not None:  # turning in place onto the next leg
            self.turn_wanted = angle_diff(corner.after, pose.yaw)
        return command

    def _guard(self, target: Command, inputs: Inputs, pose: Pose2D):
        """Guard the target; a held command still slides toward its offset, or goes on parallel."""
        scan = inputs.scan
        guarded = self.guard.scan_limit(target, scan, inputs.twist)
        busy = self.detour.active or self.make_room.active or self.retreat.active
        if not guarded.stalled or self.phase is not S.FOLLOWING or busy:
            return guarded
        tracker = self.tracker
        for held in (
            tracker.held_slide(pose, inputs.dt, scan),
            tracker.held_parallel(pose, target),
        ):
            if held is not None:
                moving = self.guard.scan_limit(held, scan, inputs.twist)
                if not moving.stalled:
                    return moving
        return guarded

    def _pivot(self, target: Command) -> Command:
        """Return target, a turn in place raised to turn.pivot_min_rate (pivot.py)."""
        # toward the turn a phase makes in place, else the controller's own heading error
        error = self.turn_wanted if self.turn_wanted is not None else self.heading_error
        return pivot_rate(target, error, self.config.turn, self.robot.limits)

    def _slides_on_emergency(self) -> bool:
        """Return True when an emergency holds only the forward motion (a slide, an avoider)."""
        tracker = self.tracker
        if self.phase is not S.FOLLOWING or tracker is None:
            return False
        if tracker.shifting:  # path shift slides out
            return self.config.path_shift.emergency_slide
        # a controller that passes obstacles itself (NeuPAN) backs off or swerves on: holding it
        # still froze the robot until the retreat, which walked it back into the same person
        return tracker.controller.avoids and self.config.safety.avoider_emergency

    def _hold_forward(self, command: Command, inputs: Inputs):
        """Stop the forward motion at once; keep a slide, the turn, an avoider's backing; guard."""
        self.shaper.hold_forward()
        scan, vy, cap = inputs.scan, command.vy, self.config.path_shift.emergency_slide_speed
        if not self.tracker.shifting:  # an avoider backs off or swerves: the guard checks it and
            # the mux caps a move toward unseen space at known_free.unseen_speed; refused whole
            # (the space right behind the body is unseen), it stood while someone walked into it
            vx = min(command.vx, 0.0)
            return self.guard.scan_limit(Command(vx, vy, command.wz), scan, inputs.twist)
        if cap > 0.0:
            vy = max(-cap, min(cap, vy))
        if vy and scan.unknown is not None and not self.tracker.slides_known(0.0, vy, scan):
            vy = 0.0  # the slide would enter space not known free
        return self.guard.scan_limit(Command(0.0, vy, command.wz), scan, inputs.twist)

    def _route_end(self):
        route = self.tracker.route
        closed = route.is_closed(self.config.loop_close_distance)
        if self.config.loop_route and closed and not self.supervisor.battery_low:
            self.lap += 1
            self._restart(0.0)
            return Command(), f'lap {self.lap} started'
        self._enter_approach(len(route) - 1, goal=True)
        return Command(), 'approaching the goal'

    def _approaching(self, inputs: Inputs, pose: Pose2D):
        self.timer += inputs.dt
        target = self.tracker.route.pose(self.target)
        step = self._approach_step(inputs, pose, target)
        timeout = self.timer > self.config.approach.timeout_sec
        if step.done or timeout:
            note = '' if step.done else f'approach timeout, {step.position_error:.2f} m off'
            if self.goal and not step.done:  # never reached: a failure, with the distance left
                self._finish(S.FAILED, f'goal not reached: {note}')
                return None, f'goal not reached: {note}'
            if self.goal:
                self._finish(S.GOAL_REACHED)
                return None, 'at the goal'
            self._enter_dwell(note)
            return Command(), f'stop {self.target}: arrived {note}'.strip()
        self.debug['target'] = target
        name = 'goal' if self.goal else f'stop {self.target}'
        message = (
            f'{name}: {step.position_error * 100:.1f} cm, {math.degrees(step.yaw_error):.1f} deg'
        )
        return step.command, message

    def _approach_step(self, inputs: Inputs, pose: Pose2D, target: Pose2D):
        # with directions the scan has no data for, an omni robot keeps its heading until it is
        # in position: turning while it translates can swing the side that leads the
        # translation into them (a blind rear, a goal facing across the last leg), and the
        # guard refuses that, while the turn in place stays within blind.turn_margin_m
        step = self.approach.step(pose, target, turn_last=blind_scan(inputs.scan))
        self.turn_wanted = step.turn or None
        return step

    def _joining(self, inputs: Inputs, pose: Pose2D):
        if self.backtrack.active:
            return self._backtracking(inputs, pose)
        if self.reverse.active:
            return self._reversing(inputs, pose)
        rejoining = self._rejoining(inputs, pose)
        if rejoining is not None:
            return rejoining
        self.timer += inputs.dt
        target = self.tracker.route.pose(self.target)
        step = self._approach_step(inputs, pose, target)
        on_route = (
            step.position_error < self.config.join.on_route and abs(step.yaw_error) < JOIN_YAW
        )
        if step.done or on_route or self.timer > self.config.join.timeout_sec:
            self.tracker.restart(float(self.tracker.route.s[self.target]))
            self._set_phase(S.FOLLOWING)
            return Command(), f'on the route at point {self.target}'
        self.debug['target'] = target
        message = (
            f'route point {self.target}: {step.position_error * 100:.0f} cm,'
            f' {math.degrees(step.yaw_error):.0f} deg'
        )
        return step.command, message

    def _dwelling(self, inputs: Inputs, pose: Pose2D):
        self.timer += inputs.dt
        dwell = float(self.tracker.route.dwell[self.target])
        timeout = dwell + self.config.hooks.inspection_timeout_sec
        waiting = self.inspection.pending > 0 and self.timer < timeout
        if self.timer < dwell or waiting:
            pending = self.inspection.pending
            note = f', {pending} inspection(s) pending' if pending else ''
            self.debug['target'] = self.tracker.route.pose(self.target)
            return Command(), f'resuming in {max(0.0, dwell - self.timer):.1f} s{note}'
        if self.inspection.pending:
            self._event(Ev.INSPECTED, self.target, f'timeout: {self.inspection.summary()}')
            self.inspection.cancel()
        self._event(Ev.DEPARTED, self.target)
        self.stops.advance()
        if self._begin_reverse(pose):
            return Command(), f'left stop {self.target}, backing up'
        self.tracker.progress.reset(
            max(self.tracker.progress.s, self.tracker.route.s[self.target])
        )
        self._set_phase(S.FOLLOWING)
        return Command(), f'left stop {self.target}'

    def _enter_approach(self, index: int, goal: bool):
        self.detour.end()
        self.target, self.goal, self.timer = index, goal, 0.0
        self.approach.reset()
        self.tracker.shift.reset()
        self._set_phase(S.APPROACHING)

    def _enter_dwell(self, note: str):
        self.timer = 0.0
        self._set_phase(S.DWELLING)
        self._event(Ev.ARRIVED, self.target, note)
        self.inspect = (self.target, self.inspection.begin())

    def _event(self, kind: Ev, index: int | None, message: str = ''):
        if index is None:
            return
        route = self.tracker.route
        dwell = float(route.dwell[index])
        self.events.append(StopEvent(kind, int(index), route.pose(index), dwell, message))
