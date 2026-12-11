from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_utils.robot import Footprint
from dharma_utils.safety import (
    rotation_room,
    stopping_distance,
    stopping_speed,
    translation_clearance,
)

FOOT = Footprint()


def test_stopping_model_is_consistent():
    for v in (0.1, 0.35, 1.0):
        d = stopping_distance(v, 0.6, 0.25)
        assert stopping_speed(d, 0.6, 0.25) == pytest.approx(v)
    assert stopping_speed(0.0, 0.6, 0.25) == 0.0
    assert stopping_speed(-1.0, 0.6, 0.25) == 0.0
    assert math.isinf(stopping_speed(math.inf, 0.6, 0.25))


def test_translation_clearance_ahead_and_beside():
    assert translation_clearance(FOOT, 1.0, 0.0, np.array([[1.4, 0.0]])) == pytest.approx(1.0)
    assert math.isinf(translation_clearance(FOOT, 1.0, 0.0, np.array([[1.4, 1.0]])))
    assert translation_clearance(FOOT, 1.0, 0.0, np.array([[0.2, 0.2]])) == 0.0


def test_point_at_origin_blocks_every_direction():
    origin = np.zeros((72, 2))
    for ux, uy in ((1, 0), (0, 1), (-1, 0)):
        assert translation_clearance(FOOT, ux, uy, origin) == 0.0
    assert rotation_room(FOOT, origin, 1.0) == 0.0


def test_rotation_room_sees_the_swept_ring():
    corner_side = np.array([[0.0, 0.45]])
    assert rotation_room(FOOT, corner_side, 1.0) < math.radians(60)
    assert math.isinf(rotation_room(FOOT, np.array([[2.0, 0.0]]), 1.0))
    assert math.isinf(rotation_room(FOOT, np.empty((0, 2)), -1.0))


def test_turn_drift_keeps_a_point_just_beyond_the_turning_circle():
    # S10-like body: half-diagonal 0.479 m. A point 0.50 m ahead is outside the turning circle,
    # so a pure rotation never reaches it, but a body that steps 0.08 m while turning does.
    s10 = Footprint(front=0.42, rear=0.42, half_width=0.23)
    ahead = np.array([[0.50, 0.0]])
    assert math.isinf(rotation_room(s10, ahead, 1.0))
    assert rotation_room(s10, ahead, 1.0, drift=0.08) == 0.0  # within the drift: no turn
    beside = np.array([[0.0, 0.40]])  # outside the drift band, inside the grown turning circle
    assert rotation_room(s10, beside, 1.0, drift=0.08) < rotation_room(s10, beside, 1.0)
    assert rotation_room(s10, ahead, -1.0, drift=0.0) == rotation_room(s10, ahead, -1.0)


def test_turn_front_clearance_keeps_a_gap_ahead_through_the_turn():
    s10 = Footprint(front=0.42, rear=0.42, half_width=0.23)
    near = np.array([[0.50, 0.0]])  # 8 cm ahead of the front edge
    assert math.isinf(rotation_room(s10, near, 1.0))
    assert rotation_room(s10, near, 1.0, front=0.10) == 0.0  # closer than 10 cm: no turn
    farther = np.array([[0.55, 0.05]])  # 13 cm ahead: a turn, shorter than without the gap
    assert 0.0 < rotation_room(s10, farther, 1.0, front=0.10) < math.inf
    beside = np.array([[0.0, 0.30]])  # 7 cm beside: the front gap alone does not hold the turn
    assert rotation_room(s10, beside, 1.0, front=0.10) > 0.0
    assert rotation_room(s10, near, 1.0, drift=0.10) == rotation_room(s10, near, 1.0, 0.10, 0.05)


def test_sector_points_blocked_and_free():
    from dharma_utils.safety import sector_points

    ranges = [4.0] * 72
    ranges[0], ranges[10], ranges[20] = 1.0, 0.0, float('nan')
    sp = sector_points(-math.pi, 2 * math.pi / 72, ranges, 4.0)
    assert sp.full_circle
    assert len(sp.points) == 1
    assert sp.blocked.sum() == 2
    assert len(sp.with_blocked()) == 3
    half = sector_points(-math.pi / 2, math.pi / 36, [4.0] * 36, 4.0)
    assert not half.full_circle
    assert not half.any_blocked
    assert half.with_blocked() is half.points


def test_sector_points_take_inf_as_free_and_minus_inf_as_blocked():
    """SectorScan.msg: ranges >= range_max are free (+inf too); <= BLOCKED or NaN are blocked."""
    from dharma_utils.safety import sector_points

    sp = sector_points(-math.pi, math.pi / 2, [math.inf, -math.inf, math.nan, 2.0], 4.0)
    assert sp.blocked.tolist() == [False, True, True, False]
    assert len(sp.points) == 1
