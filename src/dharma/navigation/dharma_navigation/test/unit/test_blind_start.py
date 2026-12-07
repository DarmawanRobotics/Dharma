"""A replanned path that starts into directions without data is refused (AUTO, partial)."""

from __future__ import annotations

import math

import numpy as np
from rig import ROBOT, darken, sector_scan

from dharma_navigation.core.planning.blind import starts_unseen
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D

FP = ROBOT.footprint
START = Pose2D(2.0, 1.0, math.pi / 2)
REAR = darken(sector_scan(np.zeros((0, 2)), 72), 135.0, 225.0).view(FP, 1.5).unseen


def path(*xy_yaw) -> list[RoutePoint]:
    return [RoutePoint(x, y, yaw) for x, y, yaw in xy_yaw]


def test_a_path_ahead_does_not_start_into_a_blind_rear():
    ahead = path(*((2.0, 1.0 + 0.1 * i, math.pi / 2) for i in range(20)))
    assert not starts_unseen(FP, START, ahead, REAR, 1.0)


def test_a_path_backward_starts_into_a_blind_rear():
    back = path(*((2.0, 1.0 - 0.1 * i, math.pi / 2) for i in range(20)))
    assert starts_unseen(FP, START, back, REAR, 1.0)


def test_turning_around_on_the_spot_sweeps_the_blind_rear():
    turn = path((2.0, 1.0, -math.pi / 2), (2.0, 0.9, -math.pi / 2), (2.0, 0.8, -math.pi / 2))
    assert starts_unseen(FP, START, turn, REAR, 1.0)


def test_only_the_start_counts():
    """A path that comes back later is checked again from where the robot is then."""
    out_and_back = path((2.0, 1.0, math.pi / 2), (2.0, 3.0, math.pi / 2), (2.0, 2.0, math.pi / 2))
    assert not starts_unseen(FP, START, out_and_back, REAR, 1.0)


def test_no_unseen_points_no_refusal():
    back = path((2.0, 1.0, math.pi / 2), (2.0, 0.0, math.pi / 2))
    assert not starts_unseen(FP, START, back, np.zeros((0, 2)), 1.0)
