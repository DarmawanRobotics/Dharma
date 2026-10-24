"""Avoidance policies, blind sectors, asymmetric smoothing and the sector scan helpers."""

import math

import numpy as np
import pytest

from dharma_navigation.core.avoidance import POLICIES, AvoidanceOut, AvoidanceShared
from dharma_navigation.core.avoidance.smoothing import AsymmetricSmoother
from dharma_navigation.core.scan import SectorScanData, body_extent
from dharma_utils.robot import Footprint

N, ANGLE_MIN = 32, -math.pi / 2
INC = math.pi / N
NAMES = ['braitenberg', 'follow_gap', 'potential_field', 'vfh']
SHARED = AvoidanceShared(safe_distance=1.5, emergency_distance=0.75, smoothing=0.0)


def scan(fn) -> SectorScanData:
    """Front scan from a function of the sector angle in degrees."""
    ranges = [fn(math.degrees(ANGLE_MIN + (i + 0.5) * INC)) for i in range(N)]
    return SectorScanData.of(ANGLE_MIN, INC, 8.0, ranges)


def make(name, shared=SHARED):
    return POLICIES.create(name, shared)


def test_every_builtin_is_registered():
    assert POLICIES.names() == NAMES


@pytest.mark.parametrize('name', NAMES)
def test_clear_path_is_untouched(name):
    out = make(name).update(scan(lambda a: 8.0))
    assert abs(out.heading_offset) < 1e-6 and out.velocity_scale == pytest.approx(1.0)
    assert not out.emergency


@pytest.mark.parametrize('name', NAMES)
def test_wall_ahead_is_an_emergency(name):
    assert make(name).update(scan(lambda a: 0.6)).emergency


@pytest.mark.parametrize('name', NAMES)
@pytest.mark.parametrize('blind', [0.0, math.nan, -1.0])
def test_blind_sectors_ahead_stop_the_robot(name, blind):
    """F1: a blind sensor (0 / NaN sectors) reads as an obstacle at the robot, not as free."""
    out = make(name).update(scan(lambda a: blind))
    assert out.emergency and out.velocity_scale == 0.0
    partly = make(name).update(scan(lambda a: blind if abs(a) < 10 else 8.0))
    assert partly.emergency


@pytest.mark.parametrize('name', ['follow_gap', 'potential_field', 'vfh'])
def test_obstacle_left_turns_right(name):
    """N4: heading_offset is in radians, + left; an obstacle left of the heading gives < 0."""
    out = make(name).update(scan(lambda a: 1.0 if 0 < a < 20 else 8.0))
    assert -math.pi / 2 < out.heading_offset < 0.0


def test_heading_offset_is_limited():
    shared = AvoidanceShared(safe_distance=1.5, smoothing=0.0, max_heading_offset_deg=10.0)
    out = make('vfh', shared).update(scan(lambda a: 1.0 if -40 < a < 60 else 8.0))
    assert abs(out.heading_offset) <= math.radians(10.0) + 1e-9


def test_smoothing_never_slows_braking():
    """F13: velocity_scale drops at once and only rises through the filter."""
    smoother = AsymmetricSmoother(0.9)
    smoother.step(AvoidanceOut(velocity_scale=1.0))
    assert smoother.step(AvoidanceOut(velocity_scale=0.1)).velocity_scale == pytest.approx(0.1)
    rising = smoother.step(AvoidanceOut(velocity_scale=1.0)).velocity_scale
    assert 0.1 < rising < 0.3
    assert smoother.step(AvoidanceOut(emergency=True)).emergency
    steering = smoother.step(AvoidanceOut(heading_offset=1.0)).heading_offset
    assert 0.0 < steering < 0.2


def test_policy_brakes_in_one_scan_with_heavy_smoothing():
    """F13: with smoothing 0.95 a person stepping in front slows the robot immediately."""
    policy = make('vfh', AvoidanceShared(safe_distance=1.5, smoothing=0.95))
    for _ in range(20):
        policy.update(scan(lambda a: 8.0))
    out = policy.update(scan(lambda a: 0.9 if abs(a) < 15 else 8.0))
    assert out.velocity_scale == pytest.approx(1.0 - (1.0 - 0.9 / 1.5))


def test_validate_distances():
    assert AvoidanceShared(safe_distance=0.5, emergency_distance=0.75).validate()


def test_sector_points_include_blocked_and_edges():
    data = SectorScanData.of(-math.pi, 2 * math.pi / 8, 5.0, [1.0, 5.0, 0.0, math.nan] + [5.0] * 4)
    pts = data.points()
    assert pts.full_circle and pts.blocked.tolist()[:4] == [False, False, True, True]
    assert len(pts.points) == 3 and len(pts.with_blocked()) == 5
    assert data.cleaned().tolist()[:4] == [1.0, 5.0, 0.0, 0.0]


def test_body_extent():
    fp = Footprint(front=0.4, rear=0.3, half_width=0.25)
    ext = body_extent(fp, np.array([0.0, math.pi / 2, math.pi]))
    assert ext == pytest.approx([0.4, 0.25, 0.3])
