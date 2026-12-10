"""Backing away from what holds an EMERGENCY: straight or diagonally back, never turning."""

# An EMERGENCY (something in the emergency cone ahead) holds every motion: a turn in place of a
# body that creeps (robot.limits.turn_forward_*) walks it into what is there, a slide goes
# sideways along what the body may hide. With retreat.enabled, an EMERGENCY seen for
# retreat.after_sec (someone passing makes no motion) backs the robot retreat.distance away,
# translating only (wz exactly 0: a yaw creeps the body forward):
# - straight back or up to retreat.max_angle_deg to either side of it (diagonally back, never
#   sideways, never forward; straight back only without vy), away from the nearest seen obstacle
#   ahead: off the centre line by more than DEAD_AHEAD_M (front-right) the diagonal
#   max_angle_deg to the other side (rear-left) or, without room there, the direction with room
#   closest to it; dead ahead (or nothing seen ahead) straight back or, without room there, the
#   diagonal closest to it with more room; never one that moves toward the obstacle;
# - only into space known free for the whole distance, as making room (room_space.py): the
#   swept body and its parts keep safety.stop_margin plus the stopping distance to seen
#   obstacles, stay out of directions without data and of unseen space (known-free rule), and
#   the guard (its pass margins, a person walking in) lets it go at MIN_SPEED to the end; with
#   the rule on but safety_unseen missing or stale it neither starts nor moves; checked every
#   tick: with the room gone it holds (zero) until the room is back or the timeout;
# - progress is the signed distance along the direction (forward coasting counts against it); it
#   ends on retreat.distance, retreat.timeout_sec, a pose jump, a yaw that turns the direction
#   forward, an interruption (pause, a stale input) or retreat.enabled switched off (zero at
#   once, everything forgotten), never because the obstacle is no longer seen; then the route,
#   making room, detours and backtrack go on as before;
# - at most retreat.attempts until the route progress gets MOVED_M past where the first one
#   started (someone following the robot never pushes it back for ever), then it holds;
# - never while another back-up goes on: make_room.on_emergency (a turn's own creep, at once)
#   goes first, and after any back-up the EMERGENCY must be seen after_sec again.
# The control mux applies its protective field as to any motion: a translation is checked along
# its own sweep, so what is ahead never stops it and what appears behind does.

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.backtrack import SPACING_M
from dharma_navigation.core.follower.room_space import DONE_M
from dharma_navigation.core.follower.state import Inputs, ScanInput
from dharma_navigation.core.follower.supervisor import Problem
from dharma_utils.math import Pose2D
from dharma_utils.safety import box_distance

STEP = math.radians(15.0)  # the candidate directions are at most this far apart
MOVED_M = 0.5  # the route progress this far past where the attempts started: they count anew
POSE_JUMP_M = 0.2  # the pose moved this far in one tick: relocalized, the retreat ends
DEAD_AHEAD_M = 0.1  # an obstacle point this close to the centre line is dead ahead
OFF_LINE_M = 0.3  # this far beside its direction: the retreat ends
GAP_SEC = 0.25  # not retreating for this long (paused, a stale input): the retreat ends
PLAN_PERIOD_SEC = 0.5  # a retreat that found no room is planned again this much later
MIN_SPEED = 0.05  # m/s: a direction the guard lets go slower at its end is not taken
INACTIVE = 'the known-free rule is inactive (no fresh safety_unseen)'
SWITCHED_OFF = 'EMERGENCY: retreat switched off (retreat.enabled false), stopped'


@dataclass
class Retreat:
    """The retreat going on, if any, how long the EMERGENCY was seen and the attempts here."""

    start: Pose2D | None = None  # where the retreat going on started
    heading: float = 0.0  # rad (map frame) of its direction
    angle: float = 0.0  # rad from straight back (+: to the left)
    distance: float = 0.0
    done: float = 0.0
    seconds: float = 0.0
    ticked: float = -math.inf  # s, its last tick
    last: Pose2D | None = None  # the pose of its last tick
    held: float = 0.0  # s the EMERGENCY has been seen, holding every motion
    attempts: int = 0
    place: float | None = None  # route progress (m) where the attempts started
    next_plan: float = -math.inf
    why: str = ''  # why the last plan found no retreat
    note: str = ''  # appended to the EMERGENCY status

    @property
    def active(self) -> bool:
        """True while retreating."""
        return self.start is not None

    def begin(self, pose: Pose2D, angle: float, distance: float, now: float, place: float):
        """Start retreating distance (m) at angle (rad from straight back) from pose."""
        self.start, self.last, self.angle, self.distance = pose, pose, angle, distance
        self.heading = pose.yaw + math.pi - angle
        self.done, self.seconds, self.ticked, self.why = 0.0, 0.0, now, ''
        self.attempts += 1
        if self.place is None:
            self.place = place

    def end(self):
        """Stop retreating (the attempts stay); the EMERGENCY must be seen after_sec again."""
        self.start, self.held, self.next_plan = None, 0.0, -math.inf

    def reset(self):
        """Forget everything (a new start, route or lap, switched off)."""
        self.end()
        self.attempts, self.place, self.why, self.note = 0, None, '', ''


class RetreatSteps:
    """Follower steps of the retreat (a mixin of Follower, like Phases)."""

    def _retreat_on_emergency(self, problem, inputs: Inputs, pose: Pose2D | None) -> bool:
        """Start a retreat once an EMERGENCY held every motion retreat.after_sec; True: started."""
        r, cfg = self.retreat, self.config.retreat
        r.note = ''
        if r.place is not None and self.tracker.progress.s > r.place + MOVED_M:
            r.attempts, r.place = 0, None  # it got on along the route
        if not cfg.enabled or problem is not Problem.EMERGENCY or not self._emergency_seen(inputs):
            r.held, r.why = 0.0, ''  # only what is seen now counts (not the release hold)
            return False
        r.held += inputs.dt
        waits = self._retreat_waits(inputs)
        if waits is not None:
            r.note = waits
            return False
        r.next_plan = inputs.now + PLAN_PERIOD_SEC
        angle = self._retreat_angle(inputs.scan)
        if angle is None:
            r.note = r.why = f' | no retreat: nothing known free {cfg.distance:.2f} m behind'
            return False
        r.begin(pose, angle, cfg.distance, inputs.now, self.tracker.progress.s)
        self.shaper.stop()
        return True

    def _retreat_waits(self, inputs: Inputs) -> str | None:
        """Return why no retreat may be planned now (the status note), or None."""
        r, cfg = self.retreat, self.config.retreat
        if r.held < cfg.after_sec - 1e-9:
            return f' | retreat in {cfg.after_sec - r.held:.1f} s'
        if r.attempts >= cfg.attempts:
            return f' | retreated {r.attempts} times here, waiting'
        if self.config.known_free.enabled and inputs.scan.unknown is None:
            return f' | no retreat: {INACTIVE}'
        return r.why if inputs.now < r.next_plan else None

    def _emergency_seen(self, inputs: Inputs) -> bool:
        """Return True when fresh avoidance reports the emergency now."""
        fresh = inputs.avoidance_age <= self.config.safety.avoidance_timeout_sec
        return fresh and inputs.avoidance is not None and inputs.avoidance.emergency

    def _retreat_speed(self) -> float:
        """Return the retreat speed: retreat.speed, backtrack.speed, unseen_speed."""
        cfg = self.config
        speed = min(cfg.retreat.speed, cfg.backtrack.speed)
        if cfg.known_free.enabled:
            speed = min(speed, cfg.known_free.unseen_speed)
        return speed

    def _retreat_angle(self, scan: ScanInput) -> float | None:
        """Return the direction (rad from straight back, +: left) to retreat in; None: none."""
        cfg = self.config.retreat
        widest = math.radians(cfg.max_angle_deg) if self.robot.can_strafe else 0.0
        angles = np.linspace(-widest, widest, 2 * math.ceil(widest / STEP - 1e-9) + 1)
        near = self._obstacle_ahead(scan)
        bearing = math.atan2(near[1], near[0]) if near is not None else 0.0
        side = near is not None and abs(near[1]) > DEAD_AHEAD_M
        prefer = -math.copysign(widest, near[1]) if side else 0.0  # the far diagonal: away
        speed, best = self._retreat_speed(), None
        for angle in angles:
            if math.cos(angle + bearing) <= 1e-9:
                continue  # it would move toward the obstacle
            unit = (-math.cos(angle), math.sin(angle))
            room = self._rear_room(scan, unit, speed)
            if room < cfg.distance - 1e-9 or not self._guard_lets(scan, unit, cfg.distance):
                continue
            key = (round(abs(angle - prefer), 6), -room)
            if best is None or key < best[0]:
                best = (key, float(angle))
        return None if best is None else best[1]

    def _guard_lets(self, scan: ScanInput, unit, distance: float) -> bool:
        """Return True when the guard lets the body go at MIN_SPEED or faster all the way."""
        body, band = self.guard.free(unit[0], unit[1], scan.seen_points)  # its pass margins
        return self.guard.speed_for(body - distance, band - distance) >= MIN_SPEED - 1e-9

    def _obstacle_ahead(self, scan: ScanInput) -> tuple[float, float] | None:
        """Return the seen obstacle point ahead nearest the body (robot frame), or None."""
        points = scan.seen_obstacles
        ahead = points[points[:, 0] > 0.0] if len(points) else points
        if not len(ahead):
            return None  # it went into the self-filter band: as if dead ahead
        near = ahead[int(np.argmin(box_distance(self.robot.footprint, ahead)))]
        return float(near[0]), float(near[1])

    def _retreating(self, inputs: Inputs, pose: Pose2D):
        """Retreat until the distance is reached (or the timeout); then the run goes on."""
        r, cfg = self.retreat, self.config.retreat
        if not cfg.enabled:  # switched off (a live parameter): stop at once, start over
            self._end_retreat(pose)
            r.reset()
            return Command(), SWITCHED_OFF
        gap, r.ticked = inputs.now - r.ticked, inputs.now
        r.seconds += inputs.dt
        jump, r.last = _apart(pose, r.last), pose
        c, s = math.cos(r.heading), math.sin(r.heading)
        dx, dy = pose.x - r.start.x, pose.y - r.start.y
        r.done, off = dx * c + dy * s, abs(dy * c - dx * s)
        a = r.heading - pose.yaw  # the direction in the robot frame now
        unit = (math.cos(a), math.sin(a))
        side, attempt = _side(r.angle), f'(attempt {r.attempts}/{cfg.attempts})'
        note = ''
        if gap > GAP_SEC:
            note = f'retreat interrupted after {r.done:.2f} m'
        elif jump > POSE_JUMP_M:
            note = f'retreat: the pose jumped {jump:.2f} m'
        elif r.done >= r.distance - DONE_M:
            note = f'retreated {r.done:.2f} m {side}'
        elif off > OFF_LINE_M:
            note = f'retreat: moved {off:.2f} m off its direction'
        elif unit[0] > -1e-9:
            note = 'retreat: the heading drifted, its direction is no longer backward'
        elif r.seconds > cfg.timeout_sec:
            note = f'retreat: timeout after {r.done:.2f} of {r.distance:.2f} m'
        if note:
            self._end_retreat(pose)
            return Command(), f'EMERGENCY: {note} {attempt}'
        message = f'EMERGENCY: retreating {max(r.done, 0.0):.2f} / {r.distance:.2f} m {side}'
        message = f'{message} {attempt}'
        if self.config.known_free.enabled and inputs.scan.unknown is None:
            self.shaper.stop()  # at once: a ramp per axis would bend the direction
            return Command(), f'{message} | waiting: {INACTIVE}'
        speed = self._retreat_speed()
        if self._rear_room(inputs.scan, unit, speed) < r.distance - r.done - 1e-9:
            self.shaper.stop()
            return Command(), f'{message} | waiting: the space {side} is not known free'
        last = self.shaper.last  # speeding up along the direction: no axis beyond max_accel
        along = max(0.0, last.vx * unit[0] + last.vy * unit[1])
        v = min(speed, along + self.robot.limits.max_accel * inputs.dt)
        return Command(v * unit[0], v * unit[1], 0.0), message

    def _end_retreat(self, pose: Pose2D):
        """Stop retreating: zero at once; the trail ahead is dropped, the run goes on here."""
        r = self.retreat
        self.backtrack.trail.drop_ahead(pose, max(r.done, 0.0) + SPACING_M + DONE_M)
        r.end()
        self.shaper.stop()
        self._resume_here(pose)


def _side(angle: float) -> str:
    """Return the direction of a retreat for the status message."""
    degrees = math.degrees(angle)
    if abs(degrees) < 0.5:
        return 'straight back'
    return f'rear-{"left" if degrees > 0.0 else "right"} {abs(degrees):.0f} deg'


def _apart(a: Pose2D, b: Pose2D | None) -> float:
    """Return the distance (m) between two poses (0 without the second)."""
    return 0.0 if b is None else math.hypot(a.x - b.x, a.y - b.y)
