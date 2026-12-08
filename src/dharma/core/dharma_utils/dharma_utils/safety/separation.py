"""Speed and separation monitoring (ISO/TS 15066): the braking model plus a moving person."""

# creep_speed (0: off) shrinks the person allowance below that speed in proportion to the speed:
# an operator who creeps up to an obstacle (REMOTE) gets closer than the full allowance permits.
# The protective distance stays continuous and grows with the speed, so the inverse is exact.

from __future__ import annotations

import math


def person_share(speed: float, creep_speed: float = 0.0) -> float:
    """Return the share (0..1) of the person allowance at speed: speed / creep_speed below it."""
    v = abs(speed)
    if creep_speed <= 0.0 or v >= creep_speed:
        return 1.0
    return v / creep_speed


def protective_distance(
    speed: float, decel: float, reaction_time: float, human_speed: float, creep_speed: float = 0.0
):
    """Return the distance (m) the robot at speed and an approaching person close until stop."""
    v = abs(speed)
    stop_time = reaction_time + v / decel
    person = human_speed * stop_time * person_share(v, creep_speed)
    return v * reaction_time + v * v / (2.0 * decel) + person


def separation_speed(
    room: float, decel: float, reaction_time: float, human_speed: float, creep_speed: float = 0.0
):
    """Return the highest speed (m/s) whose protective distance fits room (m); 0 without room."""
    if not room > 0.0:
        return 0.0
    if math.isinf(room):
        return math.inf
    full = _full_allowance_speed(room, decel, reaction_time, human_speed)
    if creep_speed <= 0.0 or full >= creep_speed:
        return full
    # below creep_speed: v t_r (1 + h / c) + v^2 (1 / 2a + h / (a c)) = room
    b = reaction_time * (1.0 + human_speed / creep_speed)
    q = 0.5 / decel + human_speed / (decel * creep_speed)
    return min(creep_speed, (-b + math.sqrt(b * b + 4.0 * q * room)) / (2.0 * q))


def _full_allowance_speed(room: float, decel: float, reaction_time: float, human_speed: float):
    """Return separation_speed() with the whole person allowance at every speed."""
    rest = room - human_speed * reaction_time
    if rest <= 0.0:
        return 0.0
    b = reaction_time + human_speed / decel
    return decel * (-b + math.sqrt(b * b + 2.0 * rest / decel))
