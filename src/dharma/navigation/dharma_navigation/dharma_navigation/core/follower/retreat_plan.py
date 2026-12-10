"""The retreat's state and its plan: which way (back, else aside), how fast, where it counts."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.path.progress import RouteProgress
from dharma_utils.math import Pose2D
from dharma_utils.safety import box_distance

STEP = math.radians(15.0)  # the candidate directions are at most this far apart
MOVED_M = 0.5  # the route progress this far past where the attempts started: they count anew
NEAR_ROUTE_M = 1.0  # a new route or lap passes this close to where the attempts started: kept
DEAD_AHEAD_M = 0.1  # an obstacle point this close to the centre line is dead ahead
MIN_SPEED = 0.05  # m/s: a direction the guard lets go slower at its end is not taken
SIDEWAYS = math.pi / 2.0  # rad from straight back: an escape grid always holds it when in range


@dataclass
class Retreat:
    """The retreat going on, if any, how long the EMERGENCY was seen and the attempts here."""

    start: Pose2D | None = None  # where the retreat going on started
    heading: float = 0.0  # rad (map frame) of its direction
    angle: float = 0.0  # rad from straight back (+: to the left)
    escape: bool = False  # beyond max_angle_deg (sideways, diagonally forward): no way back
    distance: float = 0.0
    done: float = 0.0
    seconds: float = 0.0
    ticked: float = -math.inf  # s, its last tick
    last: Pose2D | None = None  # the pose of its last tick
    held: float = 0.0  # s the EMERGENCY has been seen, holding every motion
    seen_at: float = -math.inf  # s, when it was last seen
    attempts: int = 0
    place: float | None = None  # route progress (m) where the attempts started
    anchor: Pose2D | None = None  # the pose where the attempts started (a new route: kept)
    next_plan: float = -math.inf
    why: str = ''  # why the last plan found no retreat
    note: str = ''  # appended to the EMERGENCY status

    @property
    def active(self) -> bool:
        """True while retreating."""
        return self.start is not None

    def begin(self, pose: Pose2D, angle: float, distance: float, now: float, place: float, escape):
        """Start retreating distance (m) at angle (rad from straight back) from pose."""
        self.start, self.last, self.angle, self.distance = pose, pose, angle, distance
        self.escape = escape
        self.heading = pose.yaw + math.pi - angle
        self.done, self.seconds, self.ticked, self.why = 0.0, 0.0, now, ''
        self.attempts += 1
        if self.place is None:
            self.place, self.anchor = place, pose

    def end(self):
        """Stop retreating (the attempts stay); the EMERGENCY must be seen after_sec again."""
        self.start, self.held, self.next_plan = None, 0.0, -math.inf

    def reset(self):
        """Forget everything (stopped, switched off, somewhere else)."""
        self.end()
        self.attempts, self.place, self.anchor, self.why, self.note = 0, None, None, '', ''


class RetreatPlan:
    """Planning a retreat (a mixin of Follower, through RetreatSteps)."""

    def _retreat_widest(self) -> float:
        """Return how far (rad) from straight back a retreat may go (0 without vy)."""
        return math.radians(self.config.retreat.max_angle_deg) if self.robot.can_strafe else 0.0

    def _retreat_speed(self) -> float:
        """Return the retreat speed: retreat.speed, backtrack.speed, unseen_speed."""
        cfg = self.config
        speed = min(cfg.retreat.speed, cfg.backtrack.speed)
        if cfg.known_free.enabled:
            speed = min(speed, cfg.known_free.unseen_speed)
        return speed

    def _retreat_wildest(self) -> float:
        """Return how far (rad) from straight back an escape may go (0: off, or without vy)."""
        return math.radians(self.config.retreat.escape_max_deg) if self.robot.can_strafe else 0.0

    def _retreat_bound(self) -> float:
        """Return how far (rad) from straight back the retreat going on may steer."""
        r = self.retreat  # an escape: its own angle, never more toward the front than planned
        return abs(r.angle) if r.escape else self._retreat_widest()

    def _retreat_angle(self, scan: ScanInput) -> tuple[float | None, str]:
        """Return the direction (rad from straight back, +: left) to retreat in, or why none."""
        cfg = self.config.retreat
        widest = self._retreat_widest()
        near = self._obstacle_ahead(scan)
        bearing = math.atan2(near[1], near[0]) if near is not None else 0.0
        side = near is not None and abs(near[1]) > DEAD_AHEAD_M
        away = -math.copysign(1.0, near[1]) if side else 0.0  # its far side (+1: left), dead: 0
        back = np.linspace(-widest, widest, 2 * math.ceil(widest / STEP - 1e-9) + 1)
        beyond = _beyond(widest, self._retreat_wildest())
        searches = (  # back as ever (the far diagonal away first), then aside: least forward first
            (back, lambda angle, room: (round(abs(angle - away * widest), 6), -room)),
            (
                np.concatenate((beyond, -beyond)),
                lambda angle, room: (round(abs(angle), 6), angle * away <= 0.0, -room),
            ),
        )
        guarded = False
        for angles, rank in searches:
            angle, refused = self._retreat_best(scan, angles, bearing, rank)
            if angle is not None:
                return angle, ''
            guarded = guarded or refused
        way = 'back or aside' if beyond.size else 'back'
        if guarded:
            return None, f'no way {way} {cfg.distance:.2f} m the guard lets go (its margins)'
        where = 'behind or aside' if beyond.size else 'behind'
        return None, f'nothing known free {cfg.distance:.2f} m {where}'

    def _retreat_best(self, scan: ScanInput, angles, bearing: float, rank):
        """Return the angle the checks let go ranked lowest (or None), and if the guard refused."""
        distance = self.config.retreat.distance
        speed, best, guarded = self._retreat_speed(), None, False
        for angle in angles:
            if math.cos(angle + bearing) <= 1e-9:
                continue  # it would move toward the obstacle
            unit = (-math.cos(angle), math.sin(angle))
            room = self._rear_room(scan, unit, speed)
            if room < distance - 1e-9:
                continue
            if not self._guard_lets(scan, unit, distance):
                guarded = True  # known free, but too close to something for its margins
                continue
            key = rank(angle, room)
            if best is None or key < best[0]:
                best = (key, float(angle))
        return (None if best is None else best[1]), guarded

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

    def _retreat_anew(self):
        """End a retreat on a new start, route or lap; keep the attempts where they were made."""
        r = self.retreat  # a replan (BLOCKED) must not give someone following new attempts
        r.end()
        if r.anchor is None:
            r.reset()
            return
        route = self.tracker.route
        s = RouteProgress(route).locate(r.anchor)
        foot = route.point_at(s)
        if math.hypot(foot[0] - r.anchor.x, foot[1] - r.anchor.y) > NEAR_ROUTE_M:
            r.reset()  # the new route goes elsewhere
        else:
            r.place = s


def _beyond(widest: float, wildest: float) -> np.ndarray:
    """Return the angles (rad, left) beyond widest up to wildest, STEP apart at most."""
    knots = [widest, *([SIDEWAYS] if widest < SIDEWAYS < wildest else []), wildest]
    parts = [
        np.linspace(a, b, math.ceil((b - a) / STEP - 1e-9) + 1)[1:]
        for a, b in zip(knots, knots[1:])
        if b > a + 1e-9
    ]
    return np.concatenate(parts) if parts else np.zeros(0)
