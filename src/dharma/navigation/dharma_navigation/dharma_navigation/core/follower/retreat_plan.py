"""The retreat's state and its plan: which way back, how fast, and where its attempts count."""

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

    def begin(self, pose: Pose2D, angle: float, distance: float, now: float, place: float):
        """Start retreating distance (m) at angle (rad from straight back) from pose."""
        self.start, self.last, self.angle, self.distance = pose, pose, angle, distance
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

    def _retreat_angle(self, scan: ScanInput) -> tuple[float | None, str]:
        """Return the direction (rad from straight back, +: left) to retreat in, or why none."""
        cfg = self.config.retreat
        widest = self._retreat_widest()
        angles = np.linspace(-widest, widest, 2 * math.ceil(widest / STEP - 1e-9) + 1)
        near = self._obstacle_ahead(scan)
        bearing = math.atan2(near[1], near[0]) if near is not None else 0.0
        side = near is not None and abs(near[1]) > DEAD_AHEAD_M
        prefer = -math.copysign(widest, near[1]) if side else 0.0  # the far diagonal: away
        speed, best, guarded = self._retreat_speed(), None, False
        for angle in angles:
            if math.cos(angle + bearing) <= 1e-9:
                continue  # it would move toward the obstacle
            unit = (-math.cos(angle), math.sin(angle))
            room = self._rear_room(scan, unit, speed)
            if room < cfg.distance - 1e-9:
                continue
            if not self._guard_lets(scan, unit, cfg.distance):
                guarded = True  # known free, but too close to something for its margins
                continue
            key = (round(abs(angle - prefer), 6), -room)
            if best is None or key < best[0]:
                best = (key, float(angle))
        if best is not None:
            return best[1], ''
        if guarded:
            return None, f'no way back {cfg.distance:.2f} m the guard lets go (its margins)'
        return None, f'nothing known free {cfg.distance:.2f} m behind'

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
