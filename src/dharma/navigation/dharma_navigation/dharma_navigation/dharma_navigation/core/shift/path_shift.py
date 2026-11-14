"""
Path shift for holonomic robots: slide sideways around obstacles, keep the heading.

The offset nearest the route whose corridor is clear and that the robot reaches from where it
is without sliding through a point beside it wins, with a cost on changing it so the
robot keeps its side; a way back toward the route is taken only after it stayed proposed for
return_delay_sec. The robot never leaves the route by more than max_offset: with no clear
offset it slows and stops short of the obstacle. The speed limit uses the stopping model of
dharma_utils.safety on the free distance of the target offset, the committed offset and the
offset the robot really is at. A blind scan (blocked sectors) stops the robot.

The committed offset (the one the robot executes and the off-path check compares with) moves
toward the target at offset_rate but never more than max_lead ahead of the robot: a robot that
is held does not leave its offset behind. When the speed limit holds the forward motion (or the
caller does: forward=False), the robot still slides sideways toward the committed offset
(slide, m/s); the motion guard on the 360 deg scan checks that the slide direction is clear.

Patience: held for patience_sec with no clear offset (a person or a box wider than max_offset
allows; held by the speed limit, by an emergency or by the caller's motion guard: held), path
shift searches the offsets up to search_offset with the same rules. The search ends once a
clear offset within max_offset is the target again and the committed offset is back within
max_offset; near a stop point (hold) it ends at once.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.config.shift import PathShiftConfig
from dharma_navigation.core.path.route import Route
from dharma_navigation.core.shift.corridor import Corridor
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import stopping_speed


@dataclass(frozen=True)
class ShiftOutput:
    """What path shift asks for this tick."""

    offset: float
    target: float
    speed_limit: float
    free_distance: float
    clear: bool
    blind: bool = False
    slide: float = 0.0  # m/s, +left: sideways toward the offset while forward is held
    searching: bool = False  # offsets up to search_offset (patience ran out)


HOLD_SPEED = 0.05  # m/s: a lower speed limit holds the forward motion (slide only)
SLIDE_TOLERANCE = 0.02  # m: closer to the committed offset needs no slide
SLIDE_GAIN = 1.5  # 1/s: slide speed per metre from the committed offset
SLIDE_MIN = 0.05  # m/s: slowest slide (beats the robot deadband)


class PathShift:
    """Offset choice and speed limit along one route."""

    def __init__(self, route: Route, robot: RobotProfile, config: PathShiftConfig):
        self.config = config
        self.robot = robot
        fp = robot.footprint
        n = round(config.max_offset / config.step)
        wide = max(n, round(config.search_offset / config.step))
        reach = max(config.max_offset, wide * config.step) + fp.half_width + config.clearance
        self.corridor = Corridor(route, fp, config.look_ahead, config.clearance, reach + 0.2)
        k = np.arange(-wide, wide + 1)
        self.candidates = k * config.step  # up to search_offset
        self.narrow = np.abs(k) <= n  # up to max_offset
        self.offset = 0.0
        self.target = 0.0
        self.return_since: float | None = None
        self.waited = 0.0  # s held with no clear offset
        self.searching = False

    def reset(self):
        """Back onto the route itself."""
        self.offset = self.target = 0.0
        self.return_since = None
        self.waited, self.searching = 0.0, False

    def choose(
        self, s_pts, d_pts, s_robot: float, lateral: float | None = None
    ) -> tuple[float, float, bool]:
        """Return (offset, free distance, clear) for the obstacles in route coordinates."""
        candidates = self.candidates if self.searching else self.candidates[self.narrow]
        current = self.target
        same = np.abs(candidates - current) < 1e-6
        extra = np.where(same, 0.0, self.config.switch_margin)
        free = self.corridor.free_distances(s_pts, d_pts, s_robot, candidates, extra)
        start = self.offset if lateral is None else lateral
        free[~self._reachable(candidates, free <= 0.0, start)] = 0.0
        clear = np.isinf(free)
        if clear.any():
            cost = np.abs(candidates) + self.config.switch_cost * np.abs(candidates - current)
            cost[~clear] = math.inf
            i = int(cost.argmin())
            return float(candidates[i]), math.inf, True
        best = free.max()
        ties = np.flatnonzero(free >= best - 1e-6)
        i = int(ties[np.abs(candidates[ties] - current).argmin()])
        return float(candidates[i]), float(free[i]), False

    @staticmethod
    def _reachable(candidates: np.ndarray, beside: np.ndarray, start: float) -> np.ndarray:
        """Return the candidates the robot reaches from start without sliding into a point."""
        here = int(np.abs(candidates - start).argmin())
        reachable = np.zeros(len(candidates), dtype=bool)
        reachable[here] = True
        for step in (1, -1):
            i = here + step
            while 0 <= i < len(candidates) and not beside[i]:
                reachable[i] = True
                i += step
        return reachable

    def update(
        self,
        s_robot: float,
        lateral: float,
        points: np.ndarray,
        blind: bool,
        now: float,
        dt: float,
        hold: bool = False,
        forward: bool = True,
        held: bool = False,
    ) -> ShiftOutput:
        """
        Advance one tick.

        s_robot: progress (m); lateral: measured signed distance of the robot from the route;
        points: obstacle points in the map frame; blind: the scan has blocked sectors; hold:
        go back onto the route and wait for obstacles there (near a stop point); forward: False
        holds the forward motion (speed limit 0, an emergency ahead), the slide goes on; held:
        the robot is not going forward (the guard holds it), for the patience.
        """
        if blind:
            return ShiftOutput(
                self.offset, self.target, 0.0, 0.0, False, True, 0.0, self.searching
            )
        s_pts, d_pts = self.corridor.coordinates(s_robot, points)
        if hold:
            self.target, self.return_since, clear = 0.0, None, True
            self.waited, self.searching = 0.0, False
        else:
            proposal, _, clear = self.choose(s_pts, d_pts, s_robot, lateral)
            self._accept(proposal, now)
        self._commit(lateral, dt)
        offsets = [self.target, self.offset, lateral]
        free = float(self.corridor.free_distances(s_pts, d_pts, s_robot, offsets).min())
        limit = self.speed_limit(free) if forward else 0.0
        if not hold:
            self._patience(clear, held or limit < HOLD_SPEED, dt)
        slide = self.slide(lateral) if limit < HOLD_SPEED else 0.0
        return ShiftOutput(
            self.offset, self.target, limit, free, clear, False, slide, self.searching
        )

    def _patience(self, clear: bool, held: bool, dt: float):
        """Search up to search_offset once held patience_sec with no clear offset."""
        cfg = self.config
        self.waited = 0.0 if clear or not held else self.waited + max(dt, 0.0)
        if self.searching:
            inside = max(abs(self.target), abs(self.offset)) <= cfg.max_offset + 1e-9
            self.searching = not (clear and inside)
        elif self.waited >= cfg.patience_sec and not self.narrow.all():
            self.searching = True

    def slide(self, lateral: float) -> float:
        """Return the sideways speed (m/s, +left) toward the committed offset."""
        error = self.offset - lateral
        if abs(error) <= SLIDE_TOLERANCE:
            return 0.0
        speed = min(self.config.offset_rate, max(SLIDE_MIN, SLIDE_GAIN * abs(error)))
        return math.copysign(speed, error)

    def _commit(self, lateral: float, dt: float):
        """Move the committed offset toward the target, at most max_lead ahead of the robot."""
        step = self.config.offset_rate * max(dt, 0.0)
        new = self.offset + max(-step, min(step, self.target - self.offset))
        reach = max(self.config.max_lead, abs(self.offset - lateral))
        self.offset = max(lateral - reach, min(lateral + reach, new))

    def speed_limit(self, free_distance: float) -> float:
        """Return the highest speed that still stops stop_margin before the obstacle."""
        if math.isinf(free_distance):
            return math.inf
        limits = self.robot.limits
        room = free_distance - self.config.stop_margin
        return stopping_speed(room, limits.max_decel, limits.reaction_time)

    def _accept(self, proposal: float, now: float):
        """Move away at once; back toward the route only after return_delay_sec."""
        target = self.target
        if proposal == target:
            self.return_since = None
            return
        if abs(proposal) < abs(target) and proposal * target >= 0.0:
            if self.return_since is None:
                self.return_since = now
            if now - self.return_since < self.config.return_delay_sec:
                return
        self.return_since = None
        self.target = proposal
