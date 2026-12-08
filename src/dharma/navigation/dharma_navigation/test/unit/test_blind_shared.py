"""The shared dharma_utils.safety blind geometry gives what the follower computed on its own."""

# The follower's guard had its own copy of the mux's unseen-sector check (body edge, unseen
# points, braking arc). Both now call dharma_utils.safety; the follower's former code is kept
# here, verbatim, as the reference the shared functions must match on a grid of inputs.

from __future__ import annotations

from dataclasses import replace
import itertools
import math

import numpy as np
import pytest
from rig import ROBOT, darken, sector_scan

from dharma_navigation.core.config.follower import SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.planning.blind import covers
from dharma_utils.math import Pose2D, default_rng
from dharma_utils.robot import Footprint
from dharma_utils.safety import ALLOWANCE_M, brakes_into, swept_clearance, unseen_points
from dharma_utils.safety.blind import LEAD_M, body_edge

UNSEEN_STEP = 0.05
UNSEEN_GAP = ALLOWANCE_M + 0.01
ARC_STEPS = 24
BLIND = [(135.0, 225.0), (100.0, 260.0), (45.0, 135.0), (-30.0, 30.0), (0.0, 360.0)]
SPEEDS = [-0.4, -0.1, -0.04, -0.01, -0.001, 0.0, 0.001, 0.01, 0.04, 0.1, 0.4]
TURNS = [-1.0, -0.5, -0.1, -1e-10, 0.0, 1e-10, 0.1, 0.5, 1.0]
FOOTPRINTS = [ROBOT.footprint, Footprint(front=0.5, rear=0.2, half_width=0.35)]


def reference_body_extent(footprint, angles):
    c, s = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore'):
        ahead = np.where(c < 0.0, -footprint.rear / c, math.inf)
        along = np.where(c > 0.0, footprint.front / c, ahead)
        across = np.where(np.abs(s) > 1e-12, footprint.half_width / np.abs(s), math.inf)
    return np.minimum(along, across)


def reference_unseen(footprint, angles, reach):
    g = UNSEEN_GAP
    grown = replace(footprint, front=footprint.front + g, rear=footprint.rear + g,
                    half_width=footprint.half_width + g)  # fmt: skip
    edge = reference_body_extent(grown, angles)
    steps = np.arange(0.0, reach + UNSEEN_STEP, UNSEEN_STEP)
    radii = edge[:, None] + steps[None, :]
    rays = np.broadcast_to(angles[:, None], radii.shape)
    return np.column_stack(((radii * np.cos(rays)).ravel(), (radii * np.sin(rays)).ravel()))


def reference_arc_pose(command, t):
    theta = command.wz * t
    if abs(command.wz) <= 1e-9:
        return Pose2D(command.vx * t, command.vy * t, 0.0)
    sin, one_minus_cos = math.sin(theta), 1.0 - math.cos(theta)
    x = (command.vx * sin - command.vy * one_minus_cos) / command.wz
    y = (command.vx * one_minus_cos + command.vy * sin) / command.wz
    return Pose2D(x, y, theta)


def reference_sweeps(robot, turn_margin, command, points):
    lim, fp = robot.limits, robot.footprint
    speed, turn = math.hypot(command.vx, command.vy), abs(command.wz)
    if len(points) == 0 or (speed <= 1e-6 and turn <= 1e-6):
        return False
    horizon = lim.reaction_time + max(speed / lim.max_decel, turn / lim.max_yaw_accel) / 2.0
    heading = (command.vx, command.vy) if speed > 1e-6 else (0.0, 0.0)
    for t in np.linspace(horizon / ARC_STEPS, horizon, ARC_STEPS):
        local = reference_arc_pose(command, t).inverse().apply(points)
        if covers(fp, local, heading, turn_margin):
            return True
    if not 0.0 < speed * horizon < UNSEEN_GAP + UNSEEN_STEP:
        return False
    ux, uy = command.vx / speed, command.vy / speed
    return swept_clearance(fp, ux, uy, points) <= UNSEEN_GAP + UNSEEN_STEP


@pytest.mark.parametrize('footprint', FOOTPRINTS)
def test_body_edge_is_the_followers_body_extent(footprint):
    angles = np.concatenate((np.linspace(-2 * math.pi, 2 * math.pi, 7201), [0.0, -0.0, math.pi]))
    angles = np.concatenate((angles, np.arange(-4, 5) * math.pi / 2))
    assert np.array_equal(body_edge(footprint, angles), reference_body_extent(footprint, angles))


@pytest.mark.parametrize('blind', BLIND)
@pytest.mark.parametrize('reach', [0.0, 0.3, 1.7])
def test_unseen_points_are_the_followers(blind, reach):
    data = darken(sector_scan(np.zeros((0, 2)), 72), *blind)
    for footprint in FOOTPRINTS:
        angles = data.unseen_angles()
        shared = unseen_points(footprint, angles, reach)
        assert np.array_equal(shared, reference_unseen(footprint, angles, reach))


def test_the_lead_distance_is_the_followers():
    assert LEAD_M == UNSEEN_GAP + UNSEEN_STEP


@pytest.mark.parametrize('blind', BLIND)
@pytest.mark.parametrize('margin', [0.0, 0.05, 0.10])
def test_brakes_into_decides_as_the_followers_guard(blind, margin):
    data = darken(sector_scan(np.zeros((0, 2)), 72), *blind)
    guard = MotionGuard(ROBOT, SafetyConfig(), margin)
    unseen = data.view(ROBOT.footprint, guard.reach()).unseen
    differ = []
    for vx, vy, wz in itertools.product(SPEEDS, SPEEDS, TURNS):
        command = Command(vx, vy, wz)
        shared = brakes_into(ROBOT.footprint, ROBOT.limits, command, unseen, margin)
        if shared != reference_sweeps(ROBOT, margin, command, unseen):
            differ.append((vx, vy, wz))
    assert not differ


def test_brakes_into_decides_as_the_followers_guard_on_random_commands():
    rng = default_rng(7)
    data = darken(sector_scan(np.zeros((0, 2)), 72), 120.0, 240.0)
    unseen = data.view(ROBOT.footprint, MotionGuard(ROBOT, SafetyConfig()).reach()).unseen
    differ = []
    for vx, vy, wz, margin in zip(
        rng.uniform(-0.6, 0.6, 3000),
        rng.uniform(-0.4, 0.4, 3000),
        rng.uniform(-1.2, 1.2, 3000),
        rng.uniform(0.0, 0.2, 3000),
    ):
        command = Command(float(vx), float(vy), float(wz))
        shared = brakes_into(ROBOT.footprint, ROBOT.limits, command, unseen, float(margin))
        if shared != reference_sweeps(ROBOT, float(margin), command, unseen):
            differ.append((vx, vy, wz, margin))
    assert not differ


def test_no_unseen_points_never_brake_into_anything():
    empty = np.zeros((0, 2))
    assert not brakes_into(ROBOT.footprint, ROBOT.limits, Command(0.3, 0.0, 0.5), empty, 0.1)
