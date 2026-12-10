"""Facing the motion while path shift passes an obstacle, with the gap kept ahead of turns."""

from __future__ import annotations

import numpy as np
from rig import Rig, person
from sim import route_of, straight_route

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.controllers import CONTROLLERS, ControllerLimits
from dharma_navigation.core.controllers.holonomic import HolonomicConfig
from dharma_navigation.core.follower.fsm import Follower
from dharma_utils.robot import Footprint, Limits, RobotProfile

ROUTE = route_of(straight_route(0.0, 10.0))
GAP = 0.10
S10 = RobotProfile(
    footprint=Footprint(front=0.42, rear=0.42, half_width=0.23),
    limits=Limits(
        max_vx=0.8,
        max_vy=0.4,
        max_wz=1.0,
        max_accel=0.5,
        max_decel=0.6,
        turn_drift=0.05,
        turn_front_clearance=GAP,
    ),
)


def rig_with(share: float) -> Rig:
    rig = Rig(ROUTE, FollowerConfig(require_localization=False), robot=S10)
    limits = S10.limits
    controller = CONTROLLERS.create(
        'holonomic',
        HolonomicConfig(heading_follows_motion=share),
        ControllerLimits(limits.max_vx, limits.max_vy, limits.max_wz),
    )
    rig.follower = Follower(rig.config, S10, controller)
    rig.follower.set_route(ROUTE)
    rig.obstacles = person(4.0, 0.1)
    assert rig.follower.start(rig.pose)[0]
    return rig


def ahead_gap(rig) -> float:
    """Return how far the nearest point is ahead of the front edge, within the body's width."""
    local = rig.pose.inverse().apply(rig.obstacles)
    fp = rig.robot.footprint
    lane = (np.abs(local[:, 1]) <= fp.half_width) & (local[:, 0] > 0.0)
    return float((local[lane, 0] - fp.front).min()) if lane.any() else np.inf


def body_gap(rig) -> float:
    local = rig.pose.inverse().apply(rig.obstacles)
    fp = rig.robot.footprint
    ex = np.maximum(np.maximum(local[:, 0] - fp.front, -fp.rear - local[:, 0]), 0.0)
    ey = np.maximum(np.abs(local[:, 1]) - fp.half_width, 0.0)
    return float(np.hypot(ex, ey).min())


def pass_person(rig, seconds=30.0):
    yaws, turning_gaps, gaps = [], [], []
    for _ in range(int(seconds / rig.dt)):
        before = ahead_gap(rig)
        decision = rig.tick()
        if decision.command is not None and abs(decision.command.wz) > 1e-6:
            turning_gaps.append(before)
        yaws.append(rig.pose.yaw)
        gaps.append(body_gap(rig))
        if rig.pose.x > 7.0:
            break
    return yaws, turning_gaps, gaps


def test_the_robot_turns_toward_its_way_round_and_back():
    rig = rig_with(0.6)
    yaws, _, gaps = pass_person(rig)
    assert rig.pose.x > 7.0  # got past
    assert max(abs(y) for y in yaws) > 0.1  # faced the way round
    assert abs(yaws[-1]) < 0.1  # straight again
    assert min(gaps) > 0.0


def test_no_turn_with_anything_closer_ahead_than_the_gap():
    rig = rig_with(1.0)
    _, turning, gaps = pass_person(rig)
    assert turning and min(turning) > GAP - 1e-6
    assert min(gaps) > 0.0


def test_off_by_default_the_robot_crabs_past():
    rig = rig_with(0.0)
    yaws, _, gaps = pass_person(rig)
    assert rig.pose.x > 7.0
    assert max(abs(y) for y in yaws) < 0.02
    assert min(gaps) > 0.0
