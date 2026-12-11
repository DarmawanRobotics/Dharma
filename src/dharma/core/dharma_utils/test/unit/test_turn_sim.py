"""The turn model against simulated turns that creep anything up to it, and its rate cut."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest

from dharma_utils.robot import Body, Footprint, Limits, RobotProfile
from dharma_utils.safety import MIN_TURN_RATE, turn_rate, turn_room

S10 = Footprint(front=0.42, rear=0.42, half_width=0.23)
GUARDS = Body(boxes=(0.44, 0.53, -0.07, 0.07, 0.3, 0.4, -0.53, -0.44, -0.07, 0.07, 0.3, 0.4))
GUARDED = RobotProfile(footprint=S10, body=GUARDS).footprint
CREEP = Limits(turn_forward_left=0.12, turn_forward_right=0.18)
BIASED = replace(CREEP, turn_lateral_right=0.05, turn_lateral_left=-0.03)
TOLERANCE_M = 0.015  # sampled centres and 1 deg steps: the least it may miss by


def penetration(point, x, y, yaw) -> np.ndarray:
    """Return how deep (m) point is inside the body or a part at each pose (< 0: outside)."""
    c, s = np.cos(yaw), np.sin(yaw)
    dx, dy = point[0] - x, point[1] - y
    qx, qy = c * dx + s * dy, -s * dx + c * dy
    deepest = np.full(np.shape(yaw), -np.inf)
    for centre, box in [(np.zeros(2), GUARDED), *GUARDED.boxes()]:
        rx, ry = qx - centre[0], qy - centre[1]
        depth = np.minimum(np.minimum(box.front - rx, rx + box.rear), box.half_width - np.abs(ry))
        deepest = np.maximum(deepest, depth)
    return deepest


def arc(w: float, vx: float, vy: float, angle: float):
    """Return the poses of a body turning angle (rad) at w while it creeps (vx, vy)."""
    yaw = np.linspace(0.0, angle, 240) * math.copysign(1.0, w)
    if vx == vy == 0.0:
        return np.zeros_like(yaw), np.zeros_like(yaw), yaw
    cx, cy = -vy / w, vx / w  # the turn centre
    x = cx - (np.cos(yaw) * cx - np.sin(yaw) * cy)
    y = cy - (np.sin(yaw) * cx + np.cos(yaw) * cy)
    return x, y, yaw


@pytest.mark.parametrize('limits', [CREEP, BIASED])
def test_a_turn_creeping_less_than_the_model_never_enters_what_it_allows(limits):
    rng = np.random.RandomState(11)
    worst, checked = 0.0, 0
    while checked < 250:
        w = rng.choice([-1.0, 1.0]) * rng.uniform(0.3, 1.0)
        vx, vy = limits.turn_creep(w)
        k = rng.choice([0.0, 1.0, rng.uniform()])  # none, all or some of the modelled creep
        point = rng.uniform(-1.2, 1.2, 2)
        if penetration(point, 0.0, 0.0, 0.0) > -0.01:
            continue
        room = min(math.pi, turn_room(GUARDED, point[None], w, limits, abs(w)))
        worst = max(
            worst, float(penetration(point, *arc(w, k * vx, rng.uniform() * vy, room)).max())
        )
        checked += 1
    assert worst <= TOLERANCE_M


def test_one_centre_alone_lets_a_turn_that_creeps_less_into_a_leg():
    # the review's case: a right turn at 0.3 rad/s that creeps 0.06 instead of 0.18 m/s
    point = np.array([-0.047, -0.409])
    room = min(math.pi, turn_room(GUARDED, point[None], -0.3, CREEP, 0.3))
    assert penetration(point, *arc(-0.3, 0.06, 0.0, room)).max() <= TOLERANCE_M


def test_the_rate_a_creeping_turn_is_cut_to_has_room_at_that_rate():
    drift = {'turn_drift': 0.12, 'turn_front_clearance': 0.12}
    limits = replace(CREEP, max_yaw_accel=0.5, reaction_time=0.5, turn_settle_time=0.7, **drift)
    margin = math.radians(9.0)
    rng = np.random.RandomState(5)
    cut = 0
    for _ in range(400):
        points = rng.uniform(-1.6, 1.6, (2, 2))
        if S10.contains(points, 0.15).any():
            continue
        for w in (-1.0, 0.8):
            rate = turn_rate(S10, points, w, limits, margin)
            assert rate == 0.0 or rate >= MIN_TURN_RATE  # never slower than measured
            if 0.0 < rate < abs(w):  # the mux, given that rate, lets it go as it is
                cut += 1
                assert turn_rate(S10, points, math.copysign(rate, w), limits, margin) == rate
    assert cut > 5
    # the review's case: cut to 0.55, then 0.32, which had no room at its own rate
    assert turn_rate(S10, np.array([[0.69, -0.41]]), -1.0, limits, margin) == 0.0


def test_a_pivoting_body_is_cut_as_before():
    limits = Limits(max_yaw_accel=0.5, reaction_time=0.5, turn_drift=0.12)
    point = np.array([[0.62, 0.08]])  # the front-left corner swings into it turning right
    rate = turn_rate(S10, point, -1.0, replace(limits, turn_front_clearance=0.12), 0.15)
    assert 0.0 < rate < MIN_TURN_RATE  # no floor without creep
