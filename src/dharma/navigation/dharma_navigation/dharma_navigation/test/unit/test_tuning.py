"""A12: distances from the body edge, and the tuning of path shift, detours and backing up."""

from __future__ import annotations

import math

import numpy as np
import pytest
from rig import ROBOT
from sim import route_of, straight_route

from dharma_navigation.core.avoidance import POLICIES, AvoidanceShared
from dharma_navigation.core.config.shift import BacktrackConfig, DetourConfig, PathShiftConfig
from dharma_navigation.core.follower.backtrack import WayBack
from dharma_navigation.core.follower.detour import Detour
from dharma_navigation.core.scan import SectorScanData
from dharma_navigation.core.shift.path_shift import PathShift
from dharma_utils.config import ConfigError
from dharma_utils.math import Pose2D
from dharma_utils.robot import Footprint, Limits, RobotProfile

N, ANGLE_MIN = 32, -math.pi / 2
INC = math.pi / N


def wall_ahead(distance: float) -> SectorScanData:
    """A front scan with something straight ahead at distance (m from base_link)."""
    angles = ANGLE_MIN + (np.arange(N) + 0.5) * INC
    return SectorScanData.of(ANGLE_MIN, INC, 8.0, np.where(np.abs(angles) < 0.1, distance, 8.0))


def robot(front: float) -> RobotProfile:
    return RobotProfile(footprint=Footprint(front, 0.3, 0.28), limits=Limits(max_vy=0.4))


@pytest.mark.parametrize('front', [0.4, 1.0])
def test_the_emergency_distance_is_measured_from_the_front_edge(front):
    shared = AvoidanceShared(emergency_distance=0.35, smoothing=0.0)
    near, far = (POLICIES.create('vfh', shared, robot=robot(front)) for _ in range(2))
    assert near.update(wall_ahead(front + 0.30)).emergency
    assert not far.update(wall_ahead(front + 0.40)).emergency


def test_the_default_emergency_gap_matches_the_old_distance_for_the_default_body():
    front = RobotProfile().footprint.front
    assert AvoidanceShared().emergency_distance == pytest.approx(0.75 - front)


def test_the_slide_speed_comes_from_the_configuration():
    route = route_of(straight_route(0.0, 10.0))
    default = PathShift(route, ROBOT, PathShiftConfig())
    default.offset = 0.03
    assert default.slide(0.0) == pytest.approx(0.05)  # slide_min_speed
    tuned = PathShift(route, ROBOT, PathShiftConfig(slide_min_speed=0.1, slide_tolerance=0.05))
    tuned.offset = 0.03
    assert tuned.slide(0.0) == 0.0  # inside slide_tolerance
    tuned.offset = 0.06
    assert tuned.slide(0.0) == pytest.approx(0.1)
    gain = PathShift(route, ROBOT, PathShiftConfig(slide_gain=0.5))
    gain.offset = 0.4
    assert gain.slide(0.0) == pytest.approx(0.2)


def test_stuck_speed_comes_from_the_configuration():
    creep = DetourConfig(after_sec=1.0)
    slow = DetourConfig(after_sec=1.0, stuck_speed=0.03)
    a, b = Detour(), Detour()
    for k in range(21):
        t = 0.05 * k
        pose = Pose2D(0.05 * t, 0.0, 0.0)  # 5 cm/s
        stuck_default, stuck_slow = a.stuck(t, pose, creep), b.stuck(t, pose, slow)
    assert stuck_default and not stuck_slow


def test_back_up_yaw_rate_and_look_ahead_come_from_the_configuration():
    way = WayBack.straight(Pose2D(0.0, 0.0, 0.0), 1.0)
    pose = Pose2D(0.0, 0.0, 0.5)  # turned away from the driven heading
    default = way.command(pose, 0.0, BacktrackConfig(), strafes=True)
    assert abs(default.wz) == pytest.approx(0.5)  # max_yaw_rate
    tuned = way.command(pose, 0.0, BacktrackConfig(max_yaw_rate=0.2), strafes=True)
    assert abs(tuned.wz) == pytest.approx(0.2)
    slow = way.command(Pose2D(-0.9, 0.0, 0.0), 0.9, BacktrackConfig(slow_distance=1.0), True)
    assert math.hypot(slow.vx, slow.vy) < BacktrackConfig().speed * 0.5


def test_while_reversing_the_emergency_distance_is_measured_from_the_rear_edge():
    shared = AvoidanceShared(emergency_distance=0.35, smoothing=0.0, window_deg=360.0)
    body = RobotProfile(footprint=Footprint(0.4, 0.9, 0.28), limits=Limits(max_vy=0.4))
    n, inc = 72, 2 * math.pi / 72
    angles = -math.pi + (np.arange(n) + 0.5) * inc
    behind = np.abs(np.abs(angles) - math.pi) < 0.1
    near = SectorScanData.of(-math.pi, inc, 8.0, np.where(behind, 1.15, 8.0))
    far = SectorScanData.of(-math.pi, inc, 8.0, np.where(behind, 1.30, 8.0))
    assert POLICIES.create('vfh', shared, robot=body).update(near, math.pi).emergency
    assert not POLICIES.create('vfh', shared, robot=body).update(far, math.pi).emergency


@pytest.mark.parametrize('name', POLICIES.names())
def test_an_emergency_reach_beyond_safe_distance_is_refused(name):
    """safe_distance counts from base_link, so it must pass the edge + emergency_distance."""
    with pytest.raises(ConfigError, match='safe_distance'):
        POLICIES.create(name, AvoidanceShared(safe_distance=1.3), robot=robot(1.0))
    with pytest.raises(ConfigError, match='safe_distance'):  # reach 0.75 m on the default body
        POLICIES.create(name, AvoidanceShared(safe_distance=0.5), robot=RobotProfile())
    POLICIES.create(name, AvoidanceShared(safe_distance=1.5), robot=robot(1.0))  # reach 1.35 m
