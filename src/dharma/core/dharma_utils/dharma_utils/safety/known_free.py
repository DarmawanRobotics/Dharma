"""Known-free rule: a braking sweep stays in space observed now or seen free lately."""

# perception/safety_unseen (dharma_interfaces/SectorScan in the layout of the safety scan) gives
# per sector where space stops being known free: >= range_max nowhere within it, NaN or <= 0
# (invalid input) everywhere. The follower's guard and the mux's field limit commands by it with
# these functions, so they agree:
# - translation: the unseen boundary is a phantom person (the separation model of the field); a
#   command whose braking sweep still enters it is capped at unseen_speed (ISO 3691-4:2023
#   4.8.2.1 e) i): at most 0.3 m/s in a direction where detection cannot stop it before contact);
# - rotation: the swept body (its parts too) may enter unseen space by turn_margin, no farther;
# - both at once: the turn is slowed until the braking arc keeps to that.

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
import math
from typing import NamedTuple

import numpy as np

from dharma_utils.config import param
from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety.blind import (
    UNSEEN_GAP_M,
    UNSEEN_STEP_M,
    body_contains,
    body_edge,
    brakes_into,
)
from dharma_utils.safety.separation import separation_speed
from dharma_utils.safety.stopping import stopping_yaw_rate
from dharma_utils.safety.sweep import grown, rotation_room, swept_clearance

TOPIC = 'perception/safety_unseen'
EDGES = np.array([-0.5, 0.0, 0.5])  # rays through the centre and both edges of a sector
ALL_RAYS = np.radians(np.arange(0.0, 360.0, 2.0))  # an invalid scan: unseen on every bearing
SCALE_STEPS = 8  # bisection steps of the turn along the braking arc
EPS = 1e-6


@dataclass(frozen=True)
class KnownFreeConfig:
    """The known-free rule on perception/safety_unseen (read-only; off: no change)."""

    enabled: bool = param(
        False,
        live=False,
        doc='limit every command to space observed now or seen free lately (safety_unseen)',
    )
    unseen_speed: float = param(
        0.3,
        min=0.0,
        max=1.0,
        unit='m/s',
        live=False,
        doc='fastest translation whose braking sweep enters unseen space (ISO 3691-4: <= 0.3)',
    )
    turn_margin: float = param(
        0.04,
        min=0.0,
        max=0.3,
        unit='m',
        live=False,
        doc='a turn may swing the body this far into unseen space (10 deg: about 4 cm)',
    )
    margin: float = param(
        0.0,
        min=0.0,
        max=1.0,
        unit='m',
        live=False,
        doc='gap kept to unseen space besides the phantom person allowance',
    )
    max_age_sec: float = param(
        0.5,
        min=0.05,
        max=5.0,
        unit='s',
        live=False,
        doc='safety_unseen older than the safety scan by more: rule inactive, with a warning',
    )


class Twist(NamedTuple):
    """A planar command (m/s, m/s, rad/s)."""

    vx: float
    vy: float
    wz: float


@dataclass(frozen=True, eq=False)
class UnseenSpace:
    """Where space stops being known free along rays (robot frame), beyond the body."""

    footprint: Footprint
    angles: np.ndarray
    starts: np.ndarray  # m from base_link along every ray

    @staticmethod
    def of(footprint: Footprint, angle_min, angle_increment, ranges, range_max) -> UnseenSpace:
        """Build from safety_unseen fields; an invalid scan is unseen right from the body."""
        r = np.asarray(ranges, dtype=float)
        values = (angle_min, angle_increment, range_max)
        with np.errstate(invalid='ignore'):
            invalid = np.isnan(r) | (r <= 0.0)
        if not len(r) or not all(map(math.isfinite, values)) or angle_increment == 0.0:
            invalid = np.ones(1, bool)
        if invalid.any() or not range_max > 0.0:
            return UnseenSpace(footprint, ALL_RAYS, _edge(footprint, ALL_RAYS))
        keep = r < range_max - 1e-3
        centres = angle_min + (np.flatnonzero(keep) + 0.5) * angle_increment
        angles = (centres[:, None] + EDGES[None, :] * angle_increment).ravel()
        starts = np.maximum(np.repeat(r[keep], len(EDGES)), _edge(footprint, angles))
        return UnseenSpace(footprint, angles, starts)

    @property
    def empty(self) -> bool:
        """True when no unseen space is within the scan's range."""
        return self.angles.size == 0

    @cached_property
    def boundary(self) -> np.ndarray:
        """Return the nearest unseen point of every ray."""
        return _polar(self.angles, self.starts)

    def beyond(self, margin: float) -> np.ndarray:
        """Return the nearest unseen point of every ray at least margin beyond the body."""
        edge = body_edge(grown(self.footprint, margin, margin, margin), self.angles)
        return _polar(self.angles, np.maximum(self.starts, edge))

    def points(self, reach: float) -> np.ndarray:
        """Return unseen points every UNSEEN_STEP_M along every ray up to reach (m)."""
        near = self.starts <= reach
        steps = np.arange(0.0, max(reach, 0.0) + UNSEEN_STEP_M, UNSEEN_STEP_M)
        radii = self.starts[near, None] + steps[None, :]
        a = np.broadcast_to(self.angles[near, None], radii.shape)
        inside = (radii <= reach + UNSEEN_STEP_M).ravel()
        return _polar(a.ravel()[inside], radii.ravel()[inside])

    def room(self, ux: float, uy: float, margin: float = 0.0) -> float:
        """Return how far (m) the body moves along the unit (ux, uy) before unseen space."""
        return swept_clearance(self.footprint, ux, uy, self.boundary, margin)


class UnseenFeed:
    """The newest safety_unseen; it applies while it is as new as the safety scan it serves."""

    def __init__(self, footprint: Footprint, base_frame: str, config: KnownFreeConfig):
        self.footprint, self.base, self.config = footprint, base_frame, config
        self._space: UnseenSpace | None = None
        self._stamp = -math.inf
        self.problem = f'no {TOPIC} received yet' if config.enabled else ''

    def update(self, frame_id: str, stamp: float, angle_min, angle_increment, ranges, range_max):
        """Store a safety_unseen scan (stamp in s); return its problem or ''."""
        if frame_id not in ('', self.base):
            return f'frame {frame_id!r} is not the base frame {self.base!r}'
        if not math.isfinite(stamp):
            return 'non-finite stamp'
        args = (angle_min, angle_increment, ranges, range_max)
        self._space = UnseenSpace.of(self.footprint, *args)  # invalid: unseen everywhere
        self._stamp = stamp
        return ''

    def space(self, scan_stamp: float) -> UnseenSpace | None:
        """Return the unseen space for the safety scan stamped scan_stamp (None: inactive)."""
        if not self.config.enabled:
            return None
        if self._space is None:
            self.problem = f'no {TOPIC} received yet'
            return None
        lag = scan_stamp - self._stamp
        if lag > self.config.max_age_sec:
            self.problem = f'{TOPIC} {lag:.2f} s older than the safety scan'
            return None
        self.problem = ''
        return self._space


def known_free_limit(
    cmd, limits: Limits, space: UnseenSpace, config: KnownFreeConfig, human_speed: float
) -> Twist:
    """Return cmd (vx, vy, wz) limited so its braking sweep keeps to known-free space."""
    vx, vy, wz = float(cmd.vx), float(cmd.vy), float(cmd.wz)
    if space.empty:
        return Twist(vx, vy, wz)
    speed, fp = math.hypot(vx, vy), space.footprint
    entered = False
    if speed > EPS:
        room = space.room(vx / speed, vy / speed) - config.margin
        allowed = separation_speed(room, limits.max_decel, limits.reaction_time, human_speed)
        if allowed < speed:
            entered = True
            allowed = max(allowed, config.unseen_speed)
            scale = min(1.0, allowed / speed)
            vx, vy, speed = vx * scale, vy * scale, speed * scale
    if abs(wz) > EPS:  # turn_drift is not added: turn_margin is the whole intrusion allowed
        points = space.beyond(config.turn_margin)
        if fp.parts:  # a part off base_link: every point along the rays it may sweep
            reach = space.points(fp.reach_radius)
            points = np.vstack((points, reach[~body_contains(fp, reach, config.turn_margin)]))
        room = rotation_room(fp, points, wz)
        allowed = stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)
        wz = math.copysign(min(abs(wz), allowed), wz)
    if entered or speed <= EPS or abs(wz) <= EPS:
        return Twist(vx, vy, wz)
    return _arc_limit(Twist(vx, vy, wz), limits, space, config)


def _arc_limit(cmd: Twist, limits: Limits, space: UnseenSpace, config) -> Twist:
    """Slow the turn of a moving command until its braking arc keeps to known-free space."""
    fp, speed = space.footprint, math.hypot(cmd.vx, cmd.vy)
    horizon = limits.reaction_time + 0.5 * max(
        speed / limits.max_decel, abs(cmd.wz) / limits.max_yaw_accel
    )
    reach = (speed + abs(cmd.wz) * fp.reach_radius) * horizon + fp.reach_radius
    points = space.points(reach + UNSEEN_STEP_M)
    if not brakes_into(fp, limits, cmd, points, config.turn_margin):
        return cmd
    lo, hi = 0.0, 1.0
    for _ in range(SCALE_STEPS):
        mid = 0.5 * (lo + hi)
        if brakes_into(fp, limits, cmd._replace(wz=cmd.wz * mid), points, config.turn_margin):
            hi = mid
        else:
            lo = mid
    out = cmd._replace(wz=cmd.wz * lo)
    if lo == 0.0 and brakes_into(fp, limits, out, points, config.turn_margin):
        scale = min(1.0, config.unseen_speed / speed)  # straight on enters too: the cap
        return Twist(out.vx * scale, out.vy * scale, 0.0)
    return out


def _edge(footprint: Footprint, angles: np.ndarray) -> np.ndarray:
    """Return the distance (m) along every ray to UNSEEN_GAP_M beyond the body and its parts."""
    g = UNSEEN_GAP_M
    edge = body_edge(grown(footprint, g, g, g), angles)
    c, s = np.cos(angles), np.sin(angles)
    for centre, box in footprint.boxes():
        half = np.array([box.front + g, box.half_width + g])
        lo, hi = centre - half, centre + half
        t_in, t_out = np.zeros(len(angles)), np.full(len(angles), math.inf)
        for d, a, b in ((c, lo[0], hi[0]), (s, lo[1], hi[1])):
            with np.errstate(divide='ignore', invalid='ignore'):
                t1, t2 = a / d, b / d
            across = np.abs(d) < 1e-12
            inside = (a <= 0.0) & (b >= 0.0)
            t_in = np.maximum(t_in, np.where(across, np.where(inside, -math.inf, math.inf),
                                              np.minimum(t1, t2)))  # fmt: skip
            t_out = np.minimum(t_out, np.where(across, math.inf, np.maximum(t1, t2)))
        hit = (t_in <= t_out) & np.isfinite(t_out)
        edge = np.where(hit, np.maximum(edge, t_out), edge)
    return edge


def _polar(angles: np.ndarray, radii: np.ndarray) -> np.ndarray:
    """Return (N, 2) points at the angles and radii."""
    return np.column_stack((radii * np.cos(angles), radii * np.sin(angles)))
