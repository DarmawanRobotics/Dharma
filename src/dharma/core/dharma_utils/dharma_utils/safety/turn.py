"""Turns in place of a body that creeps while it turns: the centres it may turn about."""

# A legged body does not pivot: turning in place at w it walks on at up to vx forward and vy
# sideways (limits.turn_forward_*, turn_lateral_*), so it turns about the centre (-vy/w, vx/w)
# and creeps on vx * turn_settle_time after the yaw stops. The real creep is anything from none
# to that, and a turn that creeps less sweeps other space (its rear and outer corners), so every
# check takes the least room over centres sampled from base_link to the full one (one centre, or
# the two ends, let a turn into space a smaller creep reaches). No slower than MIN_TURN_RATE: a
# slower turn was never measured, so a creeping body turns at least that fast or not at all.
# A pivoting body (no creep) is checked about base_link alone, as before.

from __future__ import annotations

import math
from typing import Callable

import numpy as np

from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety.stopping import stopping_distance, stopping_yaw_rate
from dharma_utils.safety.sweep import rotation_room

MIN_TURN_RATE = 0.3  # rad/s: the slowest turn measured; a creeping body turns no slower
FORWARD_FRACTIONS = (0.0, 0.25, 0.5, 0.75, 1.0)  # of the full forward creep, sampled
LATERAL_FRACTIONS = (0.0, 1.0)  # of the full sideways creep (when there is one)
CUT_STEPS = 4  # a cut turn is checked again at its own rate this often (then MIN_TURN_RATE)
BACKUP_STEP_M = 0.02  # backup_for_turn tries back-ups this far apart


def creeps(limits: Limits, direction: float) -> bool:
    """Return True when the body walks on while it turns in place toward sign(direction)."""
    vx, vy = limits.turn_creep(direction)
    return vx > 0.0 or vy != 0.0


def turn_creep(limits: Limits, direction: float, rate: float):
    """Return (centres (k, 2), ahead m) of rotation_room() for a turn in place at rate."""
    if not creeps(limits, direction):
        return None, 0.0
    vx, vy = limits.turn_creep(direction)
    sign = 1.0 if direction >= 0.0 else -1.0
    w = max(abs(rate), MIN_TURN_RATE)
    lateral = LATERAL_FRACTIONS if vy != 0.0 else (0.0,)
    centres = [(-sign * vy * j / w, sign * vx * i / w) for i in FORWARD_FRACTIONS for j in lateral]
    return np.array(centres), max(vx, 0.0) * limits.turn_settle_time


def creep_reach(limits: Limits, direction: float) -> float:
    """Return how much further (m) than its reach radius a creeping turn may sweep."""
    centres, ahead = turn_creep(limits, direction, MIN_TURN_RATE)
    if centres is None:
        return 0.0
    return 2.0 * float(np.hypot(centres[:, 0], centres[:, 1]).max()) + ahead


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


def turn_rate(
    footprint: Footprint, points: np.ndarray, direction: float, limits: Limits, margin=0.0
) -> float:
    """Return the fastest yaw rate (up to |direction|) that stops within its turn room."""

    def allowed(rate: float) -> float:
        room = turn_room(footprint, points, direction, limits, rate) - margin
        return stopping_yaw_rate(room, limits.max_yaw_accel, limits.reaction_time)

    return settle_rate(allowed, direction, creeps(limits, direction))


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
