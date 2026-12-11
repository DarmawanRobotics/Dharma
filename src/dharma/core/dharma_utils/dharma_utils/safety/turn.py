"""Turns in place of a body that creeps while it turns: the centres it may turn about."""

# A legged body does not pivot: turning in place at w it walks on at up to vx forward and vy
# sideways (limits.turn_forward_*, turn_lateral_*), so it turns about the centre (-vy/w, vx/w)
# and creeps on vx * turn_settle_time after the yaw stops. The real creep is anything from none
# to that, and a turn that creeps less sweeps other space (its rear and outer corners), so every
# check takes the least room over centres sampled from base_link to the full one (one centre, or
# the two ends, let a turn into space a smaller creep reaches). No slower than MIN_TURN_RATE: a
# slower turn was never measured, so a creeping body turns at least that fast or not at all.
# A pivoting body (no creep) is checked about base_link alone, as before.
#
# Rate-aware creep (limits.turn_creep_fast_rate > 0; off by default, then all is as above): the
# forward creep falls with the rate, from vx at MIN_TURN_RATE linearly to vx *
# turn_creep_fast_scale at turn_creep_fast_rate and no further (the sideways creep vy stays: it
# was not measured against the rate), so a turn at w (MIN_TURN_RATE to max_wz) turns about
# (-vy, vx * scale(w)) / w, not about the centre of the slowest turn. It ramps up from rest and
# brakes to rest through the slow rates, w / max_yaw_accel each way, creeping meanwhile at up to
# the full (vx, vy), of which the circle at w covers about half. The rest is swept too: the
# ramp-up may move the body first (each sampled centre is turned about from base_link and from
# a start scaled with it: (vx (1 - scale / 2), vy / 2) w / max_yaw_accel; a creep that lags the
# yaw sweeps from base_link), the braking grows it ahead by vx w / max_yaw_accel
# (all of it) and aside by vy w / 2 max_yaw_accel. The turn_settle_time creep after the yaw
# stops goes on at the turn's own forward creep vx * scale(w) (it settles from the creep it had:
# 50 % 0.7 s after the stop, none at 1.3 s). That replaces the room at MIN_TURN_RATE every
# creeping turn needs otherwise (settle_rate): a turn is checked at its own rate (own_rate), a
# cut again at the rate it is cut to, never slower than MIN_TURN_RATE, whose room a slower want
# needs. Planned turns (turn_fits, backup_for_turn, turn_reserve) stay at MIN_TURN_RATE (a turn
# that ends slowly), its ramp-up and braking swept.

from __future__ import annotations

import math
from typing import Callable

import numpy as np

from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety.stopping import stopping_distance, stopping_yaw_rate
from dharma_utils.safety.sweep import CREEP_COLUMNS, rotation_room

MIN_TURN_RATE = 0.3  # rad/s: the slowest turn measured; a creeping body turns no slower
FORWARD_FRACTIONS = (0.0, 0.25, 0.5, 0.75, 1.0)  # of the full forward creep, sampled
LATERAL_FRACTIONS = (0.0, 1.0)  # of the full sideways creep (when there is one)
CUT_STEPS = 4  # a cut turn is checked again at its own rate this often (then MIN_TURN_RATE)
BACKUP_STEP_M = 0.02  # backup_for_turn tries back-ups this far apart
RATE_STEPS = 30  # bisection steps of unseen_turn_rate


def creeps(limits: Limits, direction: float) -> bool:
    """Return True when the body walks on while it turns in place toward sign(direction)."""
    vx, vy = limits.turn_creep(direction)
    return vx > 0.0 or vy != 0.0


def rate_aware(limits: Limits) -> bool:
    """Return True when the creep falls with the yaw rate (limits.turn_creep_fast_rate > 0)."""
    return limits.turn_creep_fast_rate > 0.0


def creep_scale(limits: Limits, rate: float) -> float:
    """Return the forward creep at rate (rad/s), a fraction of turn_forward_* (1: as measured)."""
    fast, w, scale = limits.turn_creep_fast_rate, abs(rate), limits.turn_creep_fast_scale
    if fast <= 0.0:
        return 1.0
    if w >= fast:
        return scale  # a fast rate at or below MIN_TURN_RATE: every turn
    if w <= MIN_TURN_RATE:
        return 1.0
    return 1.0 + (scale - 1.0) * (w - MIN_TURN_RATE) / (fast - MIN_TURN_RATE)


def creep_rate(limits: Limits, rate: float) -> float:
    """Return the rate (rad/s) a rate-aware turn at rate creeps as: MIN_TURN_RATE to max_wz."""
    return max(min(abs(rate), limits.max_wz), MIN_TURN_RATE)


def turn_creep(limits: Limits, direction: float, rate: float):
    """Return (centres, ahead m) of rotation_room() for a turn in place at rate."""
    # centres (k, 2) m; rate-aware creep: (k, CREEP_COLUMNS) rows, each centre with the start
    # (ramp-up) and aside (braking) of rotation_room(), scaled with it
    if not creeps(limits, direction):
        return None, 0.0
    vx, vy = limits.turn_creep(direction)
    sign = 1.0 if direction >= 0.0 else -1.0
    lateral = LATERAL_FRACTIONS if vy != 0.0 else (0.0,)
    if not rate_aware(limits):
        w = max(abs(rate), MIN_TURN_RATE)
        centres = [
            (-sign * vy * j / w, sign * vx * i / w) for i in FORWARD_FRACTIONS for j in lateral
        ]
        return np.array(centres), max(vx, 0.0) * limits.turn_settle_time
    w = creep_rate(limits, rate)
    scale = creep_scale(limits, w)
    ramp = w / limits.max_yaw_accel  # s from rest to w, and from w to rest
    fx, side = vx * (1.0 - 0.5 * scale) * ramp, 0.5 * vy * ramp  # beyond the circle at w
    rows = [
        (-sign * vy * j / w, sign * vx * scale * i / w, start * fx * i, start * side * j, side * j)
        for i in FORWARD_FRACTIONS
        for j in lateral
        for start in ((0.0, 1.0) if i or j else (0.0,))  # the ramp-up creep, none to all of it
    ]
    ahead = max(vx, 0.0) * (ramp + scale * limits.turn_settle_time)  # settles at its own creep
    return np.array(rows).reshape(-1, CREEP_COLUMNS), ahead


def creep_reach(limits: Limits, direction: float) -> float:
    """Return how much further (m) than its reach radius a creeping turn may sweep."""
    centres, ahead = turn_creep(limits, direction, MIN_TURN_RATE)
    if centres is None:
        return 0.0
    reach = 2.0 * float(np.hypot(centres[:, 0], centres[:, 1]).max())
    if not rate_aware(limits):
        return reach + ahead
    # any rate up to max_wz: the widest centres are the slowest turn's; the ramp-up, braking and
    # settling creep is piecewise linear or convex in the rate: its farthest is at an end or at
    # turn_creep_fast_rate
    fast = min(max(limits.turn_creep_fast_rate, MIN_TURN_RATE), limits.max_wz)
    farthest = 0.0
    for rate in (MIN_TURN_RATE, fast, limits.max_wz):
        rows, after = turn_creep(limits, direction, rate)
        moved = np.hypot(rows[:, 2], rows[:, 3]) + np.abs(rows[:, 4])
        farthest = max(farthest, float(moved.max()) + after)
    return reach + farthest


def unseen_turn_rate(footprint: Footprint, limits: Limits, direction: float, speed: float):
    """Return the fastest yaw rate (rad/s) at which no point of the turning body exceeds speed."""
    # a point p turns at w |p - c| about the creep centre c (w |c| is the creep speed): at most
    # w * reach_radius plus the creep at w (turn_forward_*, rate-aware, and turn_lateral_*)
    vx, vy = limits.turn_creep(direction)
    reach = footprint.reach_radius

    def fastest(w: float) -> float:
        return w * reach + math.hypot(vx * creep_scale(limits, w), vy)

    lo, hi = 0.0, max(speed, 0.0) / reach
    if fastest(lo) >= speed:
        return 0.0
    for _ in range(RATE_STEPS):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if fastest(mid) <= speed else (lo, mid)
    return lo


def turn_room(
    footprint: Footprint, points: np.ndarray, direction: float, limits: Limits, rate=None
) -> float:
    """Return rotation_room() with the drift, front gap and creep of limits (rate: |direction|)."""
    rate = abs(direction) if rate is None else rate
    centres, ahead = turn_creep(limits, direction, rate)
    drift, front = limits.turn_drift, limits.turn_front_clearance
    return rotation_room(footprint, points, direction, drift, front, centres, ahead)


def settle_rate(allowed: Callable[[float], float], want: float, creeping: bool) -> float:
    """Return the fastest rate up to want that allowed(rate) lets go at its own rate (0: none)."""
    # a creeping turn needs room at MIN_TURN_RATE (it ramps up and slows down through it: the
    # mux sees those rates too); a cut is checked again at the rate it cut to (a slower turn
    # creeps further per rad), the widest centres bound them all
    rate = abs(want)
    if not creeping:
        return min(rate, allowed(rate))
    floor = allowed(MIN_TURN_RATE)
    if floor < MIN_TURN_RATE:
        return 0.0  # slower than any turn measured: refused
    if floor >= rate:
        return rate  # a faster turn has more room (its centres lie within the slowest's)
    for _ in range(CUT_STEPS):
        free = allowed(rate)
        if free >= rate:
            return rate
        rate = max(free, floor)
    return rate if allowed(rate) >= rate else floor


def own_rate(allowed: Callable[[float], float], want: float) -> float:
    """Return settle_rate() of a rate-aware creeping turn: every rate with its own creep."""
    # its sweep holds the ramp-up and braking through the slow rates (turn_creep): a faster turn
    # needs no room at MIN_TURN_RATE. The room is not monotonic in the rate (a faster turn creeps
    # less per rad, but ramps up and brakes longer), so a cut is checked again at the rate it
    # cut to, and the last resort is MIN_TURN_RATE; a want below it needs MIN_TURN_RATE's room
    rate = abs(want)
    if rate <= MIN_TURN_RATE:
        return rate if allowed(MIN_TURN_RATE) >= MIN_TURN_RATE else 0.0
    for _ in range(CUT_STEPS):
        free = allowed(rate)
        if free >= rate:
            return rate
        if free <= MIN_TURN_RATE:
            break
        rate = free
    return MIN_TURN_RATE if allowed(MIN_TURN_RATE) >= MIN_TURN_RATE else 0.0


def fastest_rate(allowed: Callable[[float], float], want: float, limits: Limits) -> float:
    """Return the fastest rate up to |want| that allowed(rate) lets go (settle_rate, own_rate)."""
    creeping = creeps(limits, want)
    if creeping and rate_aware(limits):
        return own_rate(allowed, want)
    return settle_rate(allowed, want, creeping)


def turn_rate(
    footprint: Footprint, points: np.ndarray, direction: float, limits: Limits, margin=0.0
) -> float:
    """Return the fastest yaw rate (up to |direction|) that stops within its turn room."""

    def allowed(rate: float) -> float:
        room = turn_room(footprint, points, direction, limits, rate) - margin
        return stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)

    return fastest_rate(allowed, direction, limits)


def turn_reserve(limits: Limits, direction: float) -> float:
    """Return the room (rad) a planned turn keeps beyond it (a creeper brakes from the floor)."""
    if not creeps(limits, direction):
        return 0.0
    return stopping_distance(MIN_TURN_RATE, limits.max_yaw_accel, limits.reaction_time)


def turn_fits(
    footprint: Footprint, points: np.ndarray, turn: float, limits: Limits, margin=0.0
) -> bool:
    """Return True when the turn (rad) has room, at the slowest rate (the widest centres)."""
    room = turn_room(footprint, points, turn, limits, MIN_TURN_RATE)
    return room - margin >= abs(turn) + turn_reserve(limits, turn)


def backup_for_turn(
    footprint: Footprint,
    points: np.ndarray,
    turn: float,
    limits: Limits,
    yaw_margin: float = 0.0,
    top: float = 0.5,
    rear: float = math.inf,
    unseen: np.ndarray | None = None,
    way: tuple[float, float] = (-1.0, 0.0),
) -> float:
    """Return the shortest back-up (m) along way after which turn (rad) fits; inf: none."""
    # points: obstacles (turn_fits, yaw_margin kept); unseen: points a turn must not reach
    # (drift and front gap not kept, as the known-free rule); rear (m): free distance along
    # way (unit, robot frame, the heading kept), the back-up never goes further
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    q = np.zeros((0, 2)) if unseen is None else np.asarray(unseen, dtype=float).reshape(-1, 2)
    unit, angle = np.asarray(way, dtype=float), abs(turn)
    centres, ahead = turn_creep(limits, turn, MIN_TURN_RATE)
    reserve = turn_reserve(limits, turn)
    for b in np.arange(0.0, min(top, max(rear, 0.0)) + 1e-9, BACKUP_STEP_M):
        shift = b * unit  # the robot moved by it: the points moved back by it
        if not turn_fits(footprint, p - shift, turn, limits, yaw_margin):
            continue
        if not len(q):
            return float(b)
        if rotation_room(footprint, q - shift, turn, 0, 0, centres, ahead) >= angle + reserve:
            return float(b)
    return math.inf
