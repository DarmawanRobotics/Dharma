"""Directions without data: body edge, unseen points, the braking arc into them."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety import (
    TURN_MARGIN_M,
    BlindConfig,
    arc_poses,
    brakes_into,
    unseen_points,
)
from dharma_utils.safety.blind import UNSEEN_GAP_M, body_edge

FOOT = Footprint(front=0.4, rear=0.3, half_width=0.25)
LIMITS = Limits()


def twist(vx=0.0, vy=0.0, wz=0.0):
    return SimpleNamespace(vx=vx, vy=vy, wz=wz)


def rear_wedge(reach: float = 1.0) -> np.ndarray:
    return unseen_points(FOOT, np.radians(np.arange(150.0, 211.0, 5.0)), reach)


def test_body_edge_along_the_axes_and_the_diagonal():
    edge = body_edge(FOOT, np.array([0.0, math.pi / 2, math.pi, -math.pi / 2]))
    assert edge == pytest.approx([0.4, 0.25, 0.3, 0.25])
    corner = math.atan2(0.25, 0.4)
    assert body_edge(FOOT, np.array([corner]))[0] == pytest.approx(math.hypot(0.4, 0.25))


def test_unseen_points_start_beyond_the_grown_body():
    points = unseen_points(FOOT, np.array([0.0, math.pi]), 0.2)
    ahead, behind = points[points[:, 0] > 0], points[points[:, 0] < 0]
    assert ahead[:, 0].min() == pytest.approx(0.4 + UNSEEN_GAP_M)
    assert behind[:, 0].max() == pytest.approx(-0.3 - UNSEEN_GAP_M)
    assert not FOOT.contains(points).any()


def test_arc_poses_quarter_circle_and_straight():
    quarter = arc_poses(twist(1.0, 0.0, 1.0), np.array([math.pi / 2]))[0]
    assert quarter == pytest.approx([1.0, 1.0, math.pi / 2])
    straight = arc_poses(twist(0.5, 0.2, 0.0), np.array([2.0]))[0]
    assert straight == pytest.approx([1.0, 0.4, 0.0])


def test_reversing_into_an_unseen_rear_is_refused_driving_ahead_is_not():
    rear = rear_wedge()
    assert brakes_into(FOOT, LIMITS, twist(vx=-0.2), rear, TURN_MARGIN_M)
    assert brakes_into(FOOT, LIMITS, twist(vx=-0.005), rear, TURN_MARGIN_M)  # slow: still
    assert not brakes_into(FOOT, LIMITS, twist(vx=0.3), rear, TURN_MARGIN_M)
    assert not brakes_into(FOOT, LIMITS, twist(), rear, TURN_MARGIN_M)  # standing still
    assert not brakes_into(FOOT, LIMITS, twist(vx=-0.3), np.zeros((0, 2)), TURN_MARGIN_M)


def test_a_turn_may_swing_the_body_into_unseen_points_by_the_margin_only():
    rear = rear_wedge()
    assert not brakes_into(FOOT, LIMITS, twist(wz=0.3), rear, 0.5)
    assert brakes_into(FOOT, LIMITS, twist(wz=1.5), rear, 0.0)


def test_blind_config_default():
    assert BlindConfig().turn_margin_m == TURN_MARGIN_M == pytest.approx(0.10)
