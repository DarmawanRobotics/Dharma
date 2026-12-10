"""Path shift for holonomic robots: slide sideways around obstacles, keep the heading."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.config.shift import PathShiftConfig
from dharma_navigation.core.path.route import Route
from dharma_navigation.core.shift.corridor import Corridor
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import ALLOWANCE_M, stopping_speed


@dataclass(frozen=True)
class ShiftOutput:
    """What path shift asks for this tick."""

    offset: float
    target: float
    speed_limit: float
    free_distance: float
    clear: bool
    blind: bool = False
    slide: float = 0.0  # m/s, +left: sideways toward the offset while forward is held or limited
    searching: bool = False  # offsets up to search_offset (patience ran out)
    wide: bool = False  # offsets up to static_max_offset (only static obstacles block the lane)


HOLD_SPEED = 0.05  # m/s: a lower speed limit holds the forward motion (slide only)


class PathShift:
    """Offset choice and speed limit along one route."""

    def __init__(
        self, route: Route, robot: RobotProfile, config: PathShiftConfig, static: bool = False
    ):
        self.config = config
        self.robot = robot
        # static (safety.static_enabled): obstacles known static keep static_clearance, and
        # when they alone block the lane the offsets go up to static_max_offset at once
        self.static = static
        fp = robot.footprint
        n = round(config.max_offset / config.step)
        search = max(n, round(config.search_offset / config.step))
        past = max(n, round(config.static_max_offset / config.step)) if static else n
        wide = max(search, past)
        clearance = max(config.clearance, config.static_clearance if static else 0.0)
        reach = max(config.max_offset, wide * config.step) + fp.half_width + clearance
        self.corridor = Corridor(route, fp, config.look_ahead, config.clearance, reach + 0.2)
        k = np.arange(-wide, wide + 1)
        self.candidates = k * config.step  # up to search_offset and static_max_offset
        self.narrow = np.abs(k) <= n  # up to max_offset
        self.search = np.abs(k) <= search  # up to search_offset
        self.past_static = np.abs(k) <= past  # up to static_max_offset
        self.offset = 0.0
        self.target = 0.0
        self.return_since: float | None = None
        self.waited = 0.0  # s held with no clear offset
        self.searching = False
        self.wide = False  # past static obstacles: offsets up to static_max_offset
        self.centred = False  # in the middle of a tight lane
        self.middle: float | None = None  # of the lane bounded ahead on both sides (choose())

    def reset(self):
        """Back onto the route itself."""
        self.offset = self.target = 0.0
        self.waited, self.searching, self.centred, self.wide = 0.0, False, False, False
        self.return_since = self.middle = None

    def grid(self, wide: bool | None = None) -> np.ndarray:
        """Return the candidate offsets now (wide: with those up to static_max_offset or not)."""
        mask = self.search if self.searching else self.narrow
        if self.wide if wide is None else wide:
            mask = mask | self.past_static
        return self.candidates[mask]

    def reach(self) -> float:
        """Return how far from the route (m) the offsets may go now."""
        cfg = self.config
        reach = max(cfg.max_offset, cfg.search_offset) if self.searching else cfg.max_offset
        return max(reach, cfg.static_max_offset) if self.wide else reach

    def beyond(self, lateral: float):
        """Keep the offsets that reach lateral (m) open: a detour ended there."""
        cfg = self.config
        self.searching = abs(lateral) > cfg.max_offset + 1e-9
        searched = max(cfg.max_offset, cfg.search_offset)
        self.wide = self.static and abs(lateral) > searched + 1e-9

    def obstacles(self, s_robot: float, points, static=None):
        """Return (s, d, clearance per point or None, how many come first and are not static)."""
        # points: the obstacles not known static (map frame); static: those known static
        cfg = self.config
        s_pts, d_pts = self.corridor.coordinates(s_robot, points)
        moving = len(s_pts)
        if static is None or not len(static):
            return s_pts, d_pts, None, moving
        s_st, d_st = self.corridor.coordinates(s_robot, static)
        s_pts, d_pts = np.concatenate((s_pts, s_st)), np.concatenate((d_pts, d_st))
        if not self.static:  # the static rule is off: every obstacle as it was
            return s_pts, d_pts, None, len(s_pts)
        clearance = np.concatenate(
            (np.full(moving, cfg.clearance), np.full(len(s_st), cfg.static_clearance))
        )
        return s_pts, d_pts, clearance, moving

    def choose(
        self,
        s_pts,
        d_pts,
        s_robot: float,
        lateral: float | None = None,
        clearance=None,
        grid=None,
        middle: float | None = None,
    ) -> tuple[float, float, bool]:
        """Return (offset, free distance, clear) for the obstacles in route coordinates."""
        # clearance: per point (None: path_shift.clearance); grid: the offsets (None: now's)
        cfg, fp = self.config, self.robot.footprint
        grid = self.grid() if grid is None else grid
        current = self.target
        start = self.offset if lateral is None else lateral
        # the current target keeps its own clearance (switch_margin for a change); a target off
        # the grid (a lane's middle) too
        offsets = np.append(grid, current)
        extra = np.append(np.full(len(grid), cfg.switch_margin), 0.0)
        gap = cfg.clearance if clearance is None else clearance
        low, high = self.corridor.bounds(
            s_pts, d_pts, s_robot, start, beside_gap=fp.half_width + gap
        )
        low, high = min(low, start) - 1e-9, max(high, start) + 1e-9  # away from it: always
        reachable = (offsets >= low) & (offsets <= high)
        reachable &= np.abs(offsets) <= float(np.abs(grid).max()) + 1e-9
        free = self.corridor.free_distances(s_pts, d_pts, s_robot, offsets, extra, False, gap)
        free[~reachable] = 0.0
        clear = np.isinf(free)
        if clear.any():
            cost = np.abs(offsets) + cfg.switch_cost * np.abs(offsets - current)
            cost[~clear] = math.inf
            i = int(cost.argmin())
            return float(offsets[i]), math.inf, True
        # no offset with its clearance: a reachable line with nothing ahead drives on, points
        # beside are passed parallel (the current one first, then the robot's own); else the
        # line with the most room ahead, the lane's middle too (1 deg sectors 3 m ahead put a
        # wall 5 cm nearer: a lane with a few cm to spare looks too narrow from afar)
        lines = [start] if middle is None else [start, middle]
        offsets = np.append(offsets, lines)
        reachable = np.append(reachable, [low <= line <= high for line in lines])
        free = self.corridor.free_distances(
            s_pts, d_pts, s_robot, offsets, passing=True, clearance=clearance
        )
        free[~reachable] = 0.0
        best = free.max()
        ties = np.flatnonzero(reachable & (free >= best - 1e-6))
        keep = [i for i in (len(grid), len(grid) + 1) if i in ties]
        i = keep[0] if keep else int(ties[np.abs(offsets[ties] - current).argmin()])
        return float(offsets[i]), float(free[i]), bool(np.isinf(free[i]))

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
        speed: float = 0.0,
        static: np.ndarray | None = None,
    ) -> ShiftOutput:
        """Advance one tick (s_robot: progress, lateral: signed offset, points: map frame)."""
        # speed: what the route allows here. A limit below it (an obstacle ahead) slides the robot
        # toward the committed offset at the slide speed; 0: only once the forward motion is held.
        # static: the obstacles known static (map frame; points: the others)
        if blind:
            return ShiftOutput(
                self.offset, self.target, 0.0, 0.0, False, True, 0.0, self.searching, self.wide
            )
        s_pts, d_pts, clr, moving = self.obstacles(s_robot, points, static)
        centre = None if hold else self._lane_centre(s_pts, d_pts, s_robot, lateral, clr)
        if hold:
            self.target, self.return_since, clear = 0.0, None, True
            self.waited, self.searching, self.centred, self.wide = 0.0, False, False, False
        elif centre is not None:
            self.target, self.return_since, clear = centre, None, True
        else:
            at = s_pts, d_pts, s_robot, lateral, clr
            proposal, _, clear = self.choose(*at, None, self.middle)
            if not clear and self._widens(*at, moving):
                wide = self.choose(*at, self.grid(wide=True))
                if wide[2]:
                    self.wide = True
                    proposal, _, clear = wide
            self._accept(proposal, now)
        self._commit(lateral, dt)
        offsets = [self.target, self.offset, lateral]
        free = self.corridor.free_distances(
            s_pts, d_pts, s_robot, offsets, passing=True, clearance=clr
        )
        free = float(free.min())
        limit = self.speed_limit(free) if forward else 0.0
        if not hold:
            self._patience(clear, held or limit < HOLD_SPEED, dt)
        # an obstacle ahead limits the forward speed: the sideways part toward the offset keeps
        # the slide speed (a carrot at the limited speed slid a few cm/s, sim 2026-12-09)
        slide = self.slide(lateral) if limit < max(speed, HOLD_SPEED) else 0.0
        return ShiftOutput(
            self.offset, self.target, limit, free, clear, False, slide, self.searching, self.wide
        )

    def _widens(self, s_pts, d_pts, s_robot: float, lateral: float, clr, moving: int) -> bool:
        """Return True when the static obstacles alone leave no clear offset in the grid."""
        # the obstacles not known static come first (moving of them): without the static ones
        # the grid has a clear offset, so a wider one may go round the static ones now
        if self.wide or clr is None or moving == len(s_pts):
            return False
        if not (self.past_static & ~(self.search if self.searching else self.narrow)).any():
            return False
        rest = slice(0, moving)
        return self.choose(s_pts[rest], d_pts[rest], s_robot, lateral, clr[rest])[2]

    def _lane_centre(self, s_pts, d_pts, s_robot: float, lateral: float, clr=None) -> float | None:
        """Return the middle of the tight lane the robot drives in, or None."""
        # clr: the clearance per point (None: path_shift.clearance), so a lane between static
        # walls keeps static_clearance to them and is as tight as the room beside the body
        cfg, fp = self.config, self.robot.footprint
        gap = fp.half_width + (cfg.clearance if clr is None else clr)
        lane = self.corridor.lane(s_pts, d_pts, s_robot, lateral, ahead_gap=gap)
        low, high, low_gap, high_gap = lane
        if math.isfinite(low) and math.isfinite(high):
            touch = fp.half_width + ALLOWANCE_M
            bounds = self.corridor.bounds
            beside_low, beside_high = bounds(s_pts, d_pts, s_robot, lateral, beside_gap=touch)
            low, high = max(low, beside_low), min(high, beside_high)
        slack = (high - low) / 2.0  # beyond the clearance on either side, in the middle
        centre = (low + high) / 2.0
        reach = math.isfinite(slack) and abs(centre) <= self.reach() + 1e-9
        self.middle = centre if reach else None  # (an open side: no middle, not centred)
        clearance = cfg.clearance if clr is None else 0.5 * (low_gap + high_gap) - fp.half_width
        tight = cfg.centre_room - clearance + (cfg.switch_margin if self.centred else 0.0)
        self.centred = 0.0 <= slack < tight and reach
        return centre if self.centred else None

    def _patience(self, clear: bool, held: bool, dt: float):
        """Search up to search_offset once held patience_sec with no clear offset."""
        cfg = self.config
        self.waited = 0.0 if clear or not held else self.waited + max(dt, 0.0)
        inside = max(abs(self.target), abs(self.offset)) <= cfg.max_offset + 1e-9
        if self.wide:
            self.wide = not (clear and inside)
        if self.searching:
            self.searching = not (clear and inside)
        elif self.waited >= cfg.patience_sec and (self.search & ~self.narrow).any():
            self.searching = True

    def slide(self, lateral: float) -> float:
        """Return the sideways speed (m/s, +left) toward the committed offset."""
        cfg, error = self.config, self.offset - lateral
        if abs(error) <= cfg.slide_tolerance:
            return 0.0
        speed = min(cfg.offset_rate, max(cfg.slide_min_speed, cfg.slide_gain * abs(error)))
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
