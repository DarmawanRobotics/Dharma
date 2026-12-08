"""The swept footprint of a straight motion and speed and separation (ISO/TS 15066)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_utils.robot import Footprint, RobotProfile
from dharma_utils.safety import (
    ALLOWANCE_M,
    box_distance,
    entry_distances,
    person_share,
    protective_distance,
    rounded_entry_distances,
    separation_speed,
    stopping_speed,
    swept_clearance,
    translation_clearance,
)

ROBOT = RobotProfile()
FP = ROBOT.footprint
LIM = ROBOT.limits
HEADING = math.radians(-36.0)


def unit(angle: float) -> np.ndarray:
    return np.array([math.cos(angle), math.sin(angle)])


def leading_corner_point(angle: float, ahead: float, inward: float) -> np.ndarray:
    """A point ahead of the rotated bounding box, inside its width (on the left)."""
    u = unit(angle)
    n = np.array([-u[1], u[0]])
    corners = FP.corners()
    return ((corners @ u).max() + ahead) * u + ((corners @ n).max() - inward) * n


def test_a_diagonal_is_not_held_by_the_rotated_bounding_box():
    point = leading_corner_point(HEADING, 0.05, 0.05)
    u = unit(HEADING)
    assert translation_clearance(FP, *u, point[None], 0.1) == pytest.approx(0.05)
    assert swept_clearance(FP, *u, point[None], 0.1) > 0.25


@pytest.mark.parametrize('angle_deg', [0.0, 90.0, 180.0, -90.0])
def test_axis_motion_is_the_corridor(angle_deg):
    rng = np.random.RandomState(5)
    points = rng.uniform(-2.5, 2.5, (500, 2))
    points = points[~FP.contains(points, 0.05)]
    u = np.round(unit(math.radians(angle_deg)), 12)
    for p in points:
        assert swept_clearance(FP, *u, p[None], 0.1) == pytest.approx(
            translation_clearance(FP, *u, p[None], 0.1)
        )


def test_entry_matches_a_sampled_sweep():
    """The widened footprint (+-margin across the motion) against a brute-force sweep."""
    rng = np.random.RandomState(7)
    steps = np.arange(0.0, 4.0, 0.002)
    for _ in range(60):
        u = unit(rng.uniform(-math.pi, math.pi))
        n = np.array([-u[1], u[0]])
        p = rng.uniform(-2.0, 2.0, 2)
        if box_distance(FP, p[None])[0] < 0.15:
            continue
        expected = math.inf
        for s in np.linspace(-0.1, 0.1, 11):
            moved = p[None, :] - steps[:, None] * u[None, :] - s * n[None, :]
            hit = FP.contains(moved)
            if hit.any():
                expected = min(expected, float(steps[np.argmax(hit)]))
        got = float(entry_distances(FP, u[0], u[1], p[None], 0.1)[0])
        assert (math.isinf(got) and math.isinf(expected)) or got == pytest.approx(
            expected, abs=0.005
        )


def test_rounded_entry_keeps_radius_from_the_footprint():
    ahead = np.array([[FP.front + 0.5, 0.0]])
    assert rounded_entry_distances(FP, 1.0, 0.0, ahead, 0.1)[0] == pytest.approx(0.4)
    corner = np.array([[FP.front + 0.3, FP.half_width + 0.06]])
    disc = 0.3 - math.sqrt(0.1**2 - 0.06**2)
    assert rounded_entry_distances(FP, 1.0, 0.0, corner, 0.1)[0] == pytest.approx(disc)
    assert math.isinf(rounded_entry_distances(FP, -1.0, 0.0, ahead, 0.1)[0])


def test_point_model_beside_and_inside():
    beside = np.array([[0.0, FP.half_width + 0.05]])
    assert math.isinf(swept_clearance(FP, 1.0, 0.0, beside, 0.1))
    assert swept_clearance(FP, 0.0, 1.0, beside, 0.1) == pytest.approx(0.05)
    diagonal = unit(math.radians(45.0))
    assert swept_clearance(FP, *diagonal, beside, 0.1) == pytest.approx(
        (0.05 - (ALLOWANCE_M - 1e-3)) * math.sqrt(2.0)
    )
    assert swept_clearance(FP, 1.0, 0.0, np.array([[0.1, 0.0]]), 0.1) == 0.0
    assert math.isinf(swept_clearance(FP, 1.0, 0.0, np.zeros((0, 2)), 0.1))


def test_asymmetric_footprint():
    fp = Footprint(front=0.6, rear=0.2, half_width=0.3)
    assert swept_clearance(fp, -1.0, 0.0, np.array([[-1.0, 0.0]])) == pytest.approx(0.8)
    assert swept_clearance(fp, 1.0, 0.0, np.array([[1.0, 0.0]])) == pytest.approx(0.4)
    assert box_distance(fp, np.array([[1.0, 0.7], [0.0, 0.0]])) == pytest.approx([0.5656854, 0])


@pytest.mark.parametrize('room', [0.05, 0.3, 1.0, 2.5])
@pytest.mark.parametrize('human', [0.0, 0.2, 0.5, 1.6])
def test_separation_speed_inverts_the_protective_distance(room, human):
    v = separation_speed(room, LIM.max_decel, LIM.reaction_time, human)
    if v > 0.0:
        d = protective_distance(v, LIM.max_decel, LIM.reaction_time, human)
        assert d == pytest.approx(room)
    else:
        assert room <= human * LIM.reaction_time + 1e-12


def test_without_a_person_it_is_the_stopping_model():
    for room in (0.0, 0.2, 1.3, math.inf):
        assert separation_speed(room, 0.6, 0.25, 0.0) == pytest.approx(
            stopping_speed(room, 0.6, 0.25)
        )
    assert separation_speed(math.nan, 0.6, 0.25, 0.5) == 0.0
    assert protective_distance(-0.5, 0.5, 0.2, 0.0) == pytest.approx(0.35)


@pytest.mark.parametrize('room', [0.01, 0.05, 0.1, 0.3, 1.0])
@pytest.mark.parametrize('creep', [0.05, 0.1, 0.3])
def test_creep_speed_inverts_the_protective_distance(room, creep):
    """Below creep_speed the person allowance shrinks with the speed: the inverse stays exact."""
    v = separation_speed(room, 0.5, 0.5, 0.5, creep)
    assert v > 0.0
    assert protective_distance(v, 0.5, 0.5, 0.5, creep) == pytest.approx(room)


def test_creep_speed_changes_nothing_above_it():
    for room in (0.3, 0.6, 1.5, math.inf):
        full = separation_speed(room, 0.5, 0.5, 0.5)
        if full >= 0.1:
            assert separation_speed(room, 0.5, 0.5, 0.5, 0.1) == full
    assert separation_speed(0.0, 0.5, 0.5, 0.5, 0.1) == 0.0
    assert separation_speed(math.nan, 0.5, 0.5, 0.5, 0.1) == 0.0
    assert protective_distance(0.4, 0.5, 0.5, 0.5, 0.1) == protective_distance(0.4, 0.5, 0.5, 0.5)


def test_creep_speed_lets_a_slow_robot_closer_and_stays_continuous():
    """At 2 cm/s the full allowance needs 0.28 m of room, below a 0.1 m/s creep speed 0.064 m."""
    assert separation_speed(0.2, 0.5, 0.5, 0.5) == 0.0  # h t_r = 0.25 m is more than the room
    slow = separation_speed(0.2, 0.5, 0.5, 0.5, 0.1)
    assert 0.02 < slow < 0.1
    assert protective_distance(0.02, 0.5, 0.5, 0.5) == pytest.approx(0.2804)
    assert protective_distance(0.02, 0.5, 0.5, 0.5, 0.1) == pytest.approx(0.0644)
    at_creep = protective_distance(0.1, 0.5, 0.5, 0.5)
    assert protective_distance(0.1 - 1e-9, 0.5, 0.5, 0.5, 0.1) == pytest.approx(at_creep)
    assert person_share(0.05, 0.1) == pytest.approx(0.5)
    assert person_share(-0.05, 0.1) == pytest.approx(0.5)
    assert person_share(0.05, 0.0) == 1.0 and person_share(0.2, 0.1) == 1.0
