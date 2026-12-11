"""Turns in place of a body that creeps: the sampled centres and making room first."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest

from dharma_utils.robot import Body, Footprint, Limits, RobotProfile
from dharma_utils.safety import (
    MIN_TURN_RATE,
    KnownFreeConfig,
    UnseenSpace,
    backup_for_turn,
    creep_reach,
    grown,
    known_free_limit,
    rotation_room,
    turn_creep,
    turn_fits,
    turn_reserve,
    turn_room,
)
from dharma_utils.safety.known_free import Twist
from dharma_utils.safety.sweep import TURN_STEPS

FP = Footprint(front=0.4, rear=0.4, half_width=0.28)
S10 = Footprint(front=0.42, rear=0.42, half_width=0.21)
GUARDS = Body(boxes=(0.44, 0.53, -0.07, 0.07, 0.3, 0.4, -0.53, -0.44, -0.07, 0.07, 0.3, 0.4))
GUARDED = RobotProfile(footprint=S10, body=GUARDS).footprint
PIVOT = Limits()
CREEP = Limits(turn_forward_left=0.13, turn_forward_right=0.18, turn_settle_time=0.7)
WALL = np.column_stack((np.full(101, 0.55), np.linspace(-1.0, 1.0, 101)))  # across at x 0.55


def reference_room(footprint, points, direction, drift=0.0, front=0.0):
    """rotation_room() as it was before the creep model (feat/blind-zones 52c5e1cf)."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if p.size == 0:
        return math.inf
    sign = 1.0 if direction >= 0.0 else -1.0
    body = grown(footprint, max(drift, front), drift, drift)
    zero = np.zeros(2)
    room = reference_turn(p, zero, body, body.inscribed_radius, body.circumscribed_radius, sign)
    for centre, part in footprint.boxes():
        box = grown(part, drift, drift, drift)
        half = np.array([box.front, box.half_width])
        inner = float(np.hypot(*np.clip(zero, centre - half, centre + half)))
        outer = float(np.hypot(*(np.abs(centre) + half)))
        room = min(room, reference_turn(p, centre, box, inner, outer, sign))
    return room


def reference_turn(p, centre, box, inner, outer, sign):
    """_turn_room() as it was."""
    if np.any(box.contains(p - centre)):
        return 0.0
    r = np.hypot(p[:, 0], p[:, 1])
    ring = p[(r >= inner) & (r <= outer + 1e-9)]
    if ring.size == 0:
        return math.inf
    for steps in TURN_STEPS:
        c, s = np.cos(-sign * steps)[:, None], np.sin(-sign * steps)[:, None]
        x, y = ring[None, :, 0], ring[None, :, 1]
        turned = np.stack((x * c - y * s, x * s + y * c), axis=-1).reshape(-1, 2)
        hits = box.contains(turned - centre).reshape(len(steps), -1).any(axis=1)
        if hits.any():
            return float(steps[int(np.argmax(hits))] - math.radians(1.0))
    return math.pi


@pytest.mark.parametrize('footprint', [FP, S10, GUARDED])
def test_without_creep_every_turn_room_is_what_it_was(footprint):
    rng = np.random.RandomState(7)
    for drift, front in ((0.0, 0.0), (0.12, 0.12), (0.05, 0.2)):
        limits = Limits(turn_drift=drift, turn_front_clearance=front)
        for _ in range(60):
            points = rng.uniform(-1.0, 1.0, (rng.randint(1, 6), 2))
            for direction in (0.7, -0.4):
                old = reference_room(footprint, points, direction, drift, front)
                assert rotation_room(footprint, points, direction, drift, front) == old
                assert turn_room(footprint, points, direction, limits) == old
                assert turn_room(footprint, points, direction, limits, rate=0.05) == old


def test_the_centres_run_from_base_link_to_the_full_creep_per_side():
    assert turn_creep(PIVOT, 0.5, 0.5) == (None, 0.0)
    centres, ahead = turn_creep(CREEP, 0.5, 0.5)
    assert ahead == pytest.approx(0.091)
    assert centres[:, 1] == pytest.approx([0.0, 0.065, 0.13, 0.195, 0.26])  # to the left
    assert not centres[:, 0].any()
    centres, ahead = turn_creep(CREEP, -0.5, 0.5)
    assert centres[:, 1].min() == pytest.approx(-0.36) and ahead == pytest.approx(0.126)
    assert turn_creep(CREEP, -0.5, 0.1)[0][:, 1].min() == pytest.approx(-0.6)  # MIN_TURN_RATE
    biased = replace(CREEP, turn_lateral_right=0.05)  # drifts left turning right: centre ahead
    centres, _ = turn_creep(biased, -0.5, 0.5)
    assert len(centres) == 10 and centres[:, 0].max() == pytest.approx(0.1)
    assert creep_reach(PIVOT, 1.0) == 0.0
    assert creep_reach(CREEP, -1.0) == pytest.approx(2.0 * 0.6 + 0.126)


def test_a_creeping_turn_never_gets_more_room_than_a_pivoting_one():
    rng = np.random.RandomState(3)
    drifting = replace(CREEP, turn_drift=0.12, turn_front_clearance=0.12)
    pivot = replace(PIVOT, turn_drift=0.12, turn_front_clearance=0.12)
    for _ in range(150):
        point = rng.uniform(-0.9, 0.9, (1, 2))
        for direction in (0.6, -0.6, 0.3):
            pivoting = turn_room(GUARDED, point, direction, pivot)
            assert turn_room(GUARDED, point, direction, drifting) <= pivoting
    behind = np.array([[-0.5, 0.4]])  # a leg behind the rear-left corner, turning right
    assert turn_room(GUARDED, behind, -0.6, drifting) <= turn_room(GUARDED, behind, -0.6, pivot)


def test_a_point_ahead_clear_of_a_pivot_turn_stops_a_creeping_one():
    ahead = np.array([[0.57, 0.0]])
    assert math.isinf(turn_room(FP, ahead, 0.5, PIVOT))
    room = turn_room(FP, ahead, 0.5, CREEP)
    assert room < math.radians(90.0)
    assert turn_room(FP, ahead, -0.5, CREEP) < room  # right turns creep further
    behind = np.array([[-0.57, 0.0]])
    assert turn_room(FP, behind, 0.5, CREEP) == pytest.approx(math.pi)  # the rear swings away


def test_the_creep_after_the_turn_keeps_the_front_clear():
    point = np.array([[0.5, 0.0]])  # 10 cm ahead: inside the 11 cm crept on after the turn
    assert math.isinf(rotation_room(FP, point, 1.0))
    assert rotation_room(FP, point, 1.0, ahead=0.11) == 0.0
    guard = np.array([[0.56, 0.0]])  # 3 cm ahead of the guard bar
    assert math.isinf(rotation_room(GUARDED, guard, 1.0, ahead=0.0))
    assert rotation_room(GUARDED, guard, 1.0, ahead=0.05) == 0.0


def test_a_wall_across_needs_a_finite_back_up_and_a_pivot_robot_none():
    turn, margin = math.radians(90.0), math.radians(9.0)
    assert backup_for_turn(FP, WALL, turn, PIVOT, margin) == 0.0
    b = backup_for_turn(FP, WALL, -turn, CREEP, margin, top=0.8)
    assert 0.1 < b < 0.8
    assert turn_fits(FP, WALL + np.array([b, 0.0]), -turn, CREEP, margin)
    shorter = WALL + np.array([b - 0.02, 0.0])  # the smallest back-up
    assert not turn_fits(FP, shorter, -turn, CREEP, margin)
    # it fits at the slowest rate with the room to stop from it: every rate the guard allows
    room = turn_room(FP, WALL + np.array([b, 0.0]), -turn, CREEP, MIN_TURN_RATE)
    assert room - margin >= turn + turn_reserve(CREEP, -turn) > turn
    left = backup_for_turn(FP, WALL, turn, CREEP, margin, top=0.8)
    assert left < b  # left turns creep less
    assert math.isinf(backup_for_turn(FP, WALL, -turn, CREEP, top=0.1))


def test_no_back_up_into_unseen_space_or_further_than_the_rear_allows():
    turn = math.radians(-90.0)
    n = 360
    theta = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    ranges = np.where(np.abs(theta) > math.radians(150.0), 0.05, 5.0)  # unseen right behind
    space = UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, ranges, 5.0)
    rear = space.room(-1.0, 0.0)
    assert rear < 0.05
    assert math.isinf(backup_for_turn(FP, WALL, turn, CREEP, rear=rear, top=0.8))
    b = backup_for_turn(FP, WALL, turn, CREEP, top=0.8)
    assert math.isinf(backup_for_turn(FP, WALL, turn, CREEP, rear=b - 0.03, top=0.8))
    assert backup_for_turn(FP, WALL, turn, CREEP, rear=b + 0.01, top=0.8) == b


def test_unseen_space_ahead_counts_for_the_turn_too():
    turn = math.radians(-90.0)
    b = backup_for_turn(FP, np.zeros((0, 2)), turn, CREEP, unseen=WALL, top=0.8)
    assert 0.0 < b <= backup_for_turn(FP, WALL, turn, CREEP, math.radians(9.0), top=0.8)
    assert backup_for_turn(FP, np.zeros((0, 2)), turn, PIVOT, unseen=WALL) == 0.0


def test_the_known_free_turn_sweeps_the_shifted_centre():
    n = 360
    theta = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    x = 0.62 / np.maximum(np.cos(theta), 1e-9)  # unseen from a line across at x 0.62
    ranges = np.where(np.abs(theta) < math.radians(60.0), x, 5.0)
    space = UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, ranges, 5.0)
    limits = Limits(max_decel=0.5, max_yaw_accel=0.5, reaction_time=0.5)
    config = KnownFreeConfig(enabled=True)
    pivot = known_free_limit(Twist(0.0, 0.0, -0.5), limits, space, config, 0.5)
    assert pivot.wz == pytest.approx(-0.5)
    creeping = replace(limits, turn_forward_right=0.18, turn_settle_time=0.7)
    slowed = known_free_limit(Twist(0.0, 0.0, -0.5), creeping, space, config, 0.5)
    assert slowed.wz == 0.0 or -0.5 < slowed.wz <= -MIN_TURN_RATE  # never slower: refused


def test_the_known_free_drift_rate_is_checked_at_the_rate_it_caps_to():
    n = 360
    theta = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    x = 0.8 / np.maximum(np.cos(theta), 1e-9)  # unseen from a line across at x 0.8
    ranges = np.where(np.abs(theta) < math.radians(60.0), x, 5.0)
    space = UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, ranges, 5.0)
    limits = Limits(max_yaw_accel=0.5, reaction_time=0.5, turn_drift=0.12)
    creeping = replace(limits, turn_forward_right=0.18, turn_settle_time=0.7)
    for rate in (0.1, 0.25, 0.4):
        config = KnownFreeConfig(enabled=True, turn_drift_rate=rate)
        out = known_free_limit(Twist(0.0, 0.0, -1.0), creeping, space, config, 0.5).wz
        assert out == 0.0 or out <= -MIN_TURN_RATE  # the floor, not the slower drift rate
        if out:  # the turn at that rate has room of its own (its own, wider creep)
            again = known_free_limit(Twist(0.0, 0.0, out), creeping, space, config, 0.5).wz
            assert again == pytest.approx(out)
