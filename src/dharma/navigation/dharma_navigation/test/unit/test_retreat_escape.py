"""An escape (retreat.escape_max_deg): sideways or diagonally forward when no way back has room."""

from __future__ import annotations

from dataclasses import replace
import math
import re

from creep_rig import FP, ROBOT
import numpy as np
import pytest
from retreat_rig import (
    AHEAD,
    FRONT_LEFT,
    FRONT_RIGHT,
    START,
    config,
    direction_deg,
    ended,
    post,
    rig_with,
)
from sim import block, step

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.shift import RetreatConfig
from dharma_navigation.core.controllers.base import Command
from dharma_utils.config import ConfigError, build
from dharma_utils.math import Pose2D

DIFF = replace(ROBOT, kinematics='diff', limits=replace(ROBOT.limits, max_vy=0.0))
# someone right behind: 0.15 m from the rear edge, straight and diagonally back up to 75 deg
# have no room for 0.3 m and the stop margin; sideways (90 deg) does
BEHIND = block(START.x - FP.rear - 0.25, START.x - FP.rear - 0.15, -2.0, 2.0)


def sliding(decision) -> bool:
    return 'EMERGENCY: retreat: sliding' in decision.report.message


def slid(decision) -> bool:
    return 'EMERGENCY: retreat: slid ' in decision.report.message


def escape_commands(rig) -> list:
    return [c for d, c in zip(rig.decisions, rig.commands) if sliding(d)]


def off_back(command) -> float:
    """Return how far (deg, +: left) a command's translation is from straight back."""
    return math.degrees(math.atan2(command.vy, -command.vx))


def away(command, point) -> bool:
    """Return True when the command has no part toward the point (robot frame)."""
    return command.vx * point[0] + command.vy * point[1] < 1e-9


def test_off_by_default_no_way_back_holds_as_before():
    assert FollowerConfig().retreat.escape_max_deg == 0.0
    for robot, cfg in ((ROBOT, config()), (DIFF, config(escape_max_deg=135.0))):  # no vy: off
        rig = rig_with(np.vstack((post(*FRONT_RIGHT), BEHIND)), cfg, robot=robot)
        rig.run(4.0)
        assert all(c.vx == c.vy == c.wz == 0.0 for c in rig.commands)
        message = rig.decisions[-1].report.message
        assert message.endswith('no retreat: nothing known free 0.30 m behind'), message


@pytest.mark.parametrize(
    'obstacles',
    [
        post(*FRONT_RIGHT),
        post(*AHEAD),
        np.vstack((post(*AHEAD), post(-FP.rear - 0.6, 0.0))),  # straight back taken: a diagonal
    ],
)
def test_with_room_back_it_backs_away_exactly_as_without_the_escape(obstacles):
    runs = []
    for escape in (0.0, 135.0):
        rig = rig_with(obstacles, config(escape_max_deg=escape))
        rig.run(8.0, until=ended)
        assert ended(rig.decisions[-1]), rig.decisions[-1].report.message
        assert not any(sliding(d) for d in rig.decisions)
        runs.append(([(c.vx, c.vy, c.wz) for c in rig.commands], rig.decisions[-1].report))
    assert runs[0] == runs[1]


@pytest.mark.parametrize(('where', 'side'), [(FRONT_RIGHT, 1.0), (FRONT_LEFT, -1.0)])
def test_with_no_way_back_it_slides_sideways_away_from_the_obstacle(where, side):
    rig = rig_with(np.vstack((post(*where), BEHIND)), config(escape_max_deg=135.0))
    rig.run(3.0, until=sliding)
    turn = 'left' if side > 0.0 else 'right'
    message = rig.decisions[-1].report.message
    assert f'EMERGENCY: retreat: sliding sideways {turn} 0.00 / 0.30 m (attempt 1/2)' == message
    rig.run(6.0, until=lambda d: not sliding(d))
    message = rig.decisions[-1].report.message
    assert message == f'EMERGENCY: retreat: slid sideways {turn} 0.30 m (attempt 1/2)', message
    commands = escape_commands(rig)
    assert len(commands) > 10
    near = (where[0] - 0.08, where[1])  # robot frame: the robot never turned
    assert all(c.wz == 0.0 and abs(c.vx) < 1e-9 and c.vy * side > 0.0 for c in commands)
    assert all(away(c, near) for c in commands)
    assert rig.pose.yaw == START.yaw
    assert direction_deg(START, rig.pose) == pytest.approx(90.0 * side, abs=1.0)
    assert math.hypot(rig.pose.x - START.x, rig.pose.y - START.y) == pytest.approx(0.3, abs=0.02)


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_with_no_way_back_nor_sideways_it_slides_diagonally_forward_away(side):
    beside = post(-FP.rear - 0.05, (FP.half_width + 0.5) * side)  # at the rear corner, aside
    where = (FRONT_RIGHT[0], FRONT_RIGHT[1] * side)
    rig = rig_with(np.vstack((post(*where), BEHIND, beside)), config(escape_max_deg=135.0))
    rig.run(9.0, until=slid)
    turn = 'left' if side > 0.0 else 'right'
    message = rig.decisions[-1].report.message
    assert message == (
        f'EMERGENCY: retreat: slid diagonally forward {turn} 0.30 m, 105 deg off straight back'
        ' (attempt 1/2)'
    ), message
    commands = [c for c in escape_commands(rig) if c.speed > 1e-6]
    assert commands and all(c.wz == 0.0 and c.vx > 0.0 and c.vy * side > 0.0 for c in commands)
    assert all(away(c, (where[0] - 0.08, where[1])) for c in commands)
    assert direction_deg(START, rig.pose) == pytest.approx(105.0 * side, abs=1.0)
    assert rig.pose.yaw == START.yaw


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_never_diagonally_forward_toward_the_obstacle(side):
    """The far side has no room; the near side has room the guard lets go, toward the obstacle."""
    cfg = config(escape_max_deg=150.0)
    cfg = replace(cfg, safety=replace(cfg.safety, lateral_margin=0.0, pass_margin=0.0))
    far = block(START.x - 1.5, START.x - 0.05, FP.half_width + 0.15, FP.half_width + 0.25)
    near = block(START.x - 1.5, START.x - 0.3, -FP.half_width - 0.57, -FP.half_width - 0.47)
    walls = np.vstack((BEHIND, far, near)) * np.array([1.0, side])  # sideways near: no room
    toward = rig_with(np.vstack((post(0.65, -0.3 * side), walls)), cfg)  # near side, ahead
    toward.run(4.0)
    assert all(c.vx == c.vy == c.wz == 0.0 for c in toward.commands)
    message = toward.decisions[-1].report.message
    assert message.endswith('no retreat: nothing known free 0.30 m behind or aside'), message
    mirrored = rig_with(np.vstack((post(0.65, 0.3 * side), walls)), cfg)  # far side, ahead
    mirrored.run(9.0, until=slid)
    turn = 'right' if side > 0.0 else 'left'  # what was toward it now has room away from it
    assert f'slid diagonally forward {turn} 0.30 m' in mirrored.decisions[-1].report.message


def test_it_steers_within_its_own_line_and_ends_beyond_it():
    rig = rig_with(np.vstack((post(*FRONT_RIGHT), BEHIND)), config(escape_max_deg=135.0))
    rig.run(3.0, until=sliding)
    for _ in range(3):
        rig.tick()
    p = rig.pose  # 90 deg is beyond max_angle_deg + 10: its own line bounds it
    rig.pose = Pose2D(p.x, p.y, p.yaw + math.radians(5.0))  # relocalized: the yaw only
    for _ in range(3):
        assert sliding(rig.tick())
    p = rig.pose
    rig.pose = Pose2D(p.x, p.y, p.yaw + math.radians(10.0))
    decision = rig.tick()
    assert 'the heading turned, its line is 105 deg off straight back' in decision.report.message
    assert decision.command.speed == 0.0 and not rig.follower.retreat.active
    moving = [c for c in escape_commands(rig) if c.speed > 1e-6]
    assert moving and all(abs(off_back(c)) <= 90.0 + 1e-6 for c in moving)


@pytest.mark.parametrize('creep', [0.04, 0.2])
def test_a_body_that_creeps_forward_while_it_slides_sideways_never_gets_forward(creep):
    cfg = config(escape_max_deg=135.0)
    cfg = replace(cfg, safety=replace(cfg.safety, check_measured=True, measured_deadband=0.05))
    rig = rig_with(np.vstack((post(*FRONT_RIGHT), BEHIND)), cfg)
    rig.run(3.0, until=sliding)
    start = rig.pose
    for _ in range(200):  # it aims back of sideways against the creep, the guard holds it
        decision = rig.follower.tick(rig.inputs())
        rig.decisions.append(decision)
        c = decision.command or Command()
        rig.commands.append(c)
        rig.measured = Command(c.vx + (creep if abs(c.vy) > 0.05 else 0.0), c.vy, c.wz)
        rig.pose = step(rig.pose, rig.measured.vx, rig.measured.vy, c.wz, rig.dt)
        rig.t += rig.dt
        local = start.inverse().apply(np.array([[rig.pose.x, rig.pose.y]]))[0]
        assert local[0] <= 0.02 + 1e-3  # FORWARD_M: never toward what is ahead
        if not sliding(decision):
            break
    assert not rig.follower.retreat.active, decision.report.message
    moving = [c for c in escape_commands(rig) if c.speed > 1e-6]
    assert moving and all(c.wz == 0.0 and 0.0 < off_back(c) <= 90.0 + 1e-6 for c in moving)


def test_the_escape_is_checked_against_max_angle_deg():
    assert RetreatConfig().validate() == []
    for escape in (0.0, 60.0, 135.0, 150.0):
        assert RetreatConfig(escape_max_deg=escape).validate() == []
    problem = 'escape_max_deg must be 0 (off) or at least max_angle_deg'
    assert RetreatConfig(escape_max_deg=45.0).validate() == [problem]
    assert RetreatConfig(max_angle_deg=30.0, escape_max_deg=45.0).validate() == []
    cfg = build(FollowerConfig, {'retreat.escape_max_deg': 135})  # an integer for a float
    assert cfg.retreat.escape_max_deg == 135.0
    with pytest.raises(ConfigError, match=re.escape(f'retreat.{problem}')):
        build(FollowerConfig, {'retreat.escape_max_deg': 30.0})
    with pytest.raises(ConfigError, match='is above 150'):
        build(FollowerConfig, {'retreat.escape_max_deg': 160.0})
