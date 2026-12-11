"""Backing away from what holds an EMERGENCY: back, else sideways or diagonally forward."""

# An EMERGENCY (something in the emergency cone ahead) holds every motion: a turn in place of a
# body that creeps (robot.limits.turn_forward_*) walks it into what is there, a slide goes
# sideways along what the body may hide. With retreat.enabled, an EMERGENCY seen for
# retreat.after_sec (someone passing makes no motion; a gap in it of GRACE_SEC or less does not
# start the wait over, a longer one or a pause does) backs the robot retreat.distance away,
# translating only (wz exactly 0: a yaw creeps the body forward):
# - straight back or up to retreat.max_angle_deg to either side of it (diagonally back;
#   straight back only without vy), away from the nearest seen obstacle ahead: off the centre
#   line by more than DEAD_AHEAD_M (front-right) the diagonal max_angle_deg to the other side
#   (rear-left) or, without room there, the direction with room closest to it; dead ahead (or
#   nothing seen ahead) straight back or, without room there, the diagonal closest to it with
#   more room; never one that moves toward it (retreat_plan.py);
# - only when no way back has room (someone behind) and retreat.escape_max_deg is on (0: off;
#   with vy only), an escape: beyond max_angle_deg up to escape_max_deg from straight back to
#   either side, sideways (90 deg) and then diagonally forward, the least forward first, among
#   equals the side away from the obstacle, then more room; never one with a part toward it
#   (nothing seen ahead: none at 90 deg or beyond), with every check below as for a way back;
# - only with the known-free rule on and fresh (known_free.enabled, safety_unseen), into space
#   known free for the whole distance, as making room (room_space.py): the swept body and its
#   parts keep safety.stop_margin plus the stopping distance to seen obstacles, stay out of
#   directions without data and of unseen space, and the guard (its pass margins, a person
#   walking in) lets it go at MIN_SPEED to the end; checked every tick: with the room gone it
#   holds (zero) until the room is back or the timeout;
# - it steers along its line (the pose, LOOK_M ahead on it), within max_angle_deg (an escape:
#   its own angle) of straight back in the robot frame, so a body that creeps forward while it
#   slides is held on it; the guard cuts the command along its own direction (no ramp per axis
#   bends it sideways);
# - progress is the signed distance along the line (forward coasting counts against it); it
#   ends on retreat.distance, retreat.timeout_sec, a pose jump, OFF_LINE_M beside its line,
#   FORWARD_M forward of where it started (an escape diagonally forward: of its line), the line
#   or the motion so far more than ANGLE_TOL beyond max_angle_deg (an escape: its own angle)
#   from straight back (a yaw, creep), an interruption (pause, a stale input) or
#   retreat.enabled switched off (zero at once, everything forgotten), never because the
#   obstacle is no longer seen; then the route, making room, detours and backtrack go on as
#   before (a diagonal retreat or an escape leaves no trail: backtrack goes straight back);
# - at most retreat.attempts until the route progress gets MOVED_M past where the first one
#   started, kept over a new route or lap passing there (a replan); backtrack still backs up
#   once stuck backtrack.after_sec (its own attempts);
# - never while another back-up goes on: make_room.on_emergency (a turn's own creep, at once)
#   goes first, and after any back-up the EMERGENCY must be seen after_sec again.
# The control mux applies its protective field as to any motion: a translation is checked along
# its own sweep, so what is ahead never stops it and what appears behind or beside does.

from __future__ import annotations

import math

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.backtrack import SPACING_M
from dharma_navigation.core.follower.guard import excess
from dharma_navigation.core.follower.retreat_plan import MOVED_M, RetreatPlan
from dharma_navigation.core.follower.room_space import DONE_M
from dharma_navigation.core.follower.state import Inputs
from dharma_navigation.core.follower.supervisor import Problem
from dharma_utils.math import Pose2D, angle_diff

POSE_JUMP_M = 0.2  # the pose moved this far in one tick: relocalized, the retreat ends
OFF_LINE_M = 0.1  # this far beside its line: the retreat ends
FORWARD_M = 0.02  # this far forward of where it started: the retreat ends
GAP_SEC = 0.25  # not retreating for this long (paused, a stale input): the retreat ends
GRACE_SEC = 0.3  # the EMERGENCY not seen this long: the wait for after_sec starts over
PLAN_PERIOD_SEC = 0.5  # a retreat that found no room is planned again this much later
LOOK_M = 0.05  # it steers toward the point this far ahead on its line
SETTLE_M = 0.1  # moved this far, the direction moved so far is checked
ANGLE_TOL = math.radians(10.0)  # beyond max_angle_deg from straight back: the retreat ends
INACTIVE = 'the known-free rule is inactive (no fresh safety_unseen)'
RULE_OFF = 'the known-free rule is off (known_free.enabled false)'
SWITCHED_OFF = 'EMERGENCY: retreat switched off (retreat.enabled false), stopped'


class RetreatSteps(RetreatPlan):
    """Follower steps of the retreat (a mixin of Follower, like Phases)."""

    def _retreat_on_emergency(self, problem, inputs: Inputs, pose: Pose2D | None) -> bool:
        """Start a retreat once an EMERGENCY held every motion retreat.after_sec; True: started."""
        r, cfg = self.retreat, self.config.retreat
        r.note = ''
        if r.place is not None and self.tracker.progress.s > r.place + MOVED_M:
            r.attempts, r.place, r.anchor = 0, None, None  # it got on along the route
        if inputs.now - r.seen_at > GRACE_SEC:  # also after a pause: only what is seen counts
            r.held, r.why = 0.0, ''
        if not cfg.enabled or problem is not Problem.EMERGENCY or not self._emergency_seen(inputs):
            return False  # the release hold does not count
        r.held, r.seen_at = r.held + inputs.dt, inputs.now
        waits = self._retreat_waits(inputs)
        if waits is not None:
            r.note = waits
            return False
        r.next_plan = inputs.now + PLAN_PERIOD_SEC
        angle, why = self._retreat_angle(inputs.scan)
        if angle is None:
            r.note = r.why = f' | no retreat: {why}'
            return False
        escape = abs(angle) > self._retreat_widest() + 1e-9  # sideways, diagonally forward
        r.begin(pose, angle, cfg.distance, inputs.now, self.tracker.progress.s, escape)
        self.shaper.stop()
        return True

    def _retreat_waits(self, inputs: Inputs) -> str | None:
        """Return why no retreat may be planned now (the status note), or None."""
        r, cfg = self.retreat, self.config.retreat
        if r.attempts >= cfg.attempts:
            return f' | retreated {r.attempts} times here, no more retreats'
        rule = self._rule_problem(inputs)
        if rule:
            return f' | no retreat: {rule}'
        if r.held < cfg.after_sec - 1e-9:
            return f' | retreat in {cfg.after_sec - r.held:.1f} s'
        return r.why if inputs.now < r.next_plan else None

    def _rule_problem(self, inputs: Inputs) -> str:
        """Return why the known-free rule does not apply now (off, stale), or ''."""
        if not self.config.known_free.enabled:
            return RULE_OFF  # whatever scan.unknown holds (only the rule keeps unseen space out)
        return INACTIVE if inputs.scan.unknown is None else ''

    def _emergency_seen(self, inputs: Inputs) -> bool:
        """Return True when fresh avoidance reports the emergency now."""
        fresh = inputs.avoidance_age <= self.config.safety.avoidance_timeout_sec
        return fresh and inputs.avoidance is not None and inputs.avoidance.emergency

    def _retreating(self, inputs: Inputs, pose: Pose2D):
        """Retreat until the distance is reached (or the timeout); then the run goes on."""
        r, cfg = self.retreat, self.config.retreat
        if not cfg.enabled:  # switched off (a live parameter): stop at once, start over
            self._end_retreat(pose)
            r.reset()
            return Command(), SWITCHED_OFF
        note = self._retreat_over(inputs, pose)
        side, attempt = _side(r.angle, r.escape), f'(attempt {r.attempts}/{cfg.attempts})'
        if note:
            self._end_retreat(pose)
            return Command(), f'EMERGENCY: {note} {attempt}'
        going = _going(r, f'{max(0.0, r.done):.2f} / {r.distance:.2f} m', ended=False)
        message = f'EMERGENCY: {going} {attempt}'
        rule = self._rule_problem(inputs)
        if rule:
            self.shaper.stop()  # at once: a ramp per axis would bend the direction
            return Command(), f'{message} | waiting: {rule}'
        speed = self._retreat_speed()
        unit = self._retreat_unit(inputs, pose, speed)
        if self._rear_room(inputs.scan, unit, speed) < r.distance - r.done - 1e-9:
            self.shaper.stop()
            return Command(), f'{message} | waiting: the space {side} is not known free'
        last = self.shaper.last  # speeding up along the direction: no axis beyond max_accel
        along = max(0.0, last.vx * unit[0] + last.vy * unit[1])
        v = min(speed, along + self.robot.limits.max_accel * inputs.dt)
        return Command(v * unit[0], v * unit[1], 0.0), message

    def _retreat_over(self, inputs: Inputs, pose: Pose2D) -> str:
        """Track the retreat; return why it is over ('' while it goes on)."""
        r = self.retreat
        gap, r.ticked = inputs.now - r.ticked, inputs.now
        r.seconds += inputs.dt
        jump, r.last = _apart(pose, r.last), pose
        c, s = math.cos(r.heading), math.sin(r.heading)
        dx, dy = pose.x - r.start.x, pose.y - r.start.y
        r.done, off = dx * c + dy * s, abs(dy * c - dx * s)
        widest = self._retreat_bound() + ANGLE_TOL  # max_angle_deg, an escape its own angle
        line = _off_back(r.heading - pose.yaw)  # its line in the robot frame now
        moved = _off_back(math.atan2(dy, dx) - r.start.yaw)  # the motion so far, start frame
        forward = dx * math.cos(r.start.yaw) + dy * math.sin(r.start.yaw)
        ahead = max(-math.cos(r.angle), 0.0)  # the forward part of its line (diagonally forward)
        forward -= max(r.done, 0.0) * ahead  # forward of its line: of where it started if none
        crept = f'it crept {forward:.2f} m forward{" of its line" if ahead > 0.0 else ""}'
        late = r.seconds > self.config.retreat.timeout_sec
        turned = f'the heading turned, its line is {_deg(line)} deg off straight back'
        checks = (  # the first that holds ends it
            (gap > GAP_SEC, f'retreat interrupted after {r.done:.2f} m'),
            (jump > POSE_JUMP_M, f'retreat: the pose jumped {jump:.2f} m'),
            (r.done >= r.distance - DONE_M, _going(r, f'{r.done:.2f} m', ended=True)),
            (off > OFF_LINE_M, f'retreat: moved {off:.2f} m off its line, stopped'),
            (abs(line) > widest, f'retreat: {turned}'),
            (forward > FORWARD_M, f'retreat: {crept}, stopped'),
            (
                math.hypot(dx, dy) > SETTLE_M and abs(moved) > widest,
                f'retreat: it moved {_deg(moved)} deg off straight back (creep), stopped',
            ),
            (late, f'retreat: timeout after {r.done:.2f} of {r.distance:.2f} m'),
        )
        return next((note for over, note in checks if over), '')

    def _retreat_unit(self, inputs: Inputs, pose: Pose2D, speed: float) -> tuple[float, float]:
        """Return the direction (robot frame) that keeps the motion on the retreat's line."""
        r = self.retreat  # toward its line LOOK_M ahead, against the measured creep beside it
        ahead = max(r.done, 0.0) + LOOK_M
        x, y = r.start.x + ahead * math.cos(r.heading), r.start.y + ahead * math.sin(r.heading)
        steer = _off_back(math.atan2(y - pose.y, x - pose.x) - pose.yaw)
        ux, uy = -math.cos(steer), math.sin(steer)
        safety = self.config.safety
        if inputs.twist is not None and safety.check_measured and self.robot.can_strafe:
            ex, ey = excess(self.shaper.last, inputs.twist)
            along = ex * ux + ey * uy
            px, py = ex - along * ux, ey - along * uy  # the creep beside the line
            if math.hypot(px, py) > safety.measured_deadband:
                steer = math.atan2(speed * uy - py, -(speed * ux - px))
        bound = self._retreat_bound()
        steer = min(max(steer, -bound), bound)
        return -math.cos(steer), math.sin(steer)

    def _retreat_shape(self, target: Command, guarded: Command) -> Command:
        """Return the retreat cut by the guard along its own direction (no ramp per axis)."""
        k = 1.0 if target.speed > 1e-9 else 0.0  # the guard's cut, the same on both axes
        for want, got in ((target.vx, guarded.vx), (target.vy, guarded.vy)):
            if abs(want) > 1e-9:
                k = min(k, max(got / want, 0.0))
        return self.shaper.place(Command(target.vx * k, target.vy * k, 0.0))

    def _end_retreat(self, pose: Pose2D):
        """Stop retreating: zero at once; the trail ahead is dropped, the run goes on here."""
        r, trail = self.retreat, self.backtrack.trail
        if abs(r.angle) > 1e-6:
            trail.clear()  # its way back would cross the diagonal: backtrack goes straight back
        else:
            trail.drop_ahead(pose, max(r.done, 0.0) + SPACING_M + DONE_M)
        r.end()
        self.shaper.stop()
        self._resume_here(pose)


def _off_back(direction: float) -> float:
    """Return how far (rad, +: left) a direction (robot frame) is from straight back."""
    return angle_diff(math.pi, direction)


def _deg(angle: float) -> str:
    return f'{abs(math.degrees(angle)):.0f}'


def _side(angle: float, escape: bool = False) -> str:
    """Return the direction of a retreat for the status message."""
    degrees = math.degrees(angle)
    if abs(degrees) < 0.5:
        return 'straight back'
    turn = 'left' if degrees > 0.0 else 'right'
    if not escape:
        return f'rear-{turn} {abs(degrees):.0f} deg'
    if abs(abs(degrees) - 90.0) < 0.5:
        return f'sideways {turn}'
    return f'diagonally {"back" if abs(degrees) < 90.0 else "forward"} {turn}'


def _going(r, distance: str, ended: bool) -> str:
    """Return the status of the retreat r gone distance: back, or an escape (sliding aside)."""
    side = _side(r.angle, r.escape)
    if not r.escape:
        return f'{"retreated" if ended else "retreating"} {distance} {side}'
    off = '' if side.startswith('sideways') else f', {_deg(r.angle)} deg off straight back'
    return f'retreat: {"slid" if ended else "sliding"} {side} {distance}{off}'


def _apart(a: Pose2D, b: Pose2D | None) -> float:
    """Return the distance (m) between two poses (0 without the second)."""
    return 0.0 if b is None else math.hypot(a.x - b.x, a.y - b.y)
