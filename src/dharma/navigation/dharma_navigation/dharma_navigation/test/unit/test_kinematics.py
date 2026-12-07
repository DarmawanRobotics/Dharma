"""A7: the follower's controller and avoidance mode follow robot.kinematics (omni and diff)."""

from __future__ import annotations

from dataclasses import replace
import math

import pytest
from rig import ROBOT, Rig, S, person
from sim import LOOP, noisy_route, route_of

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.kinematics import for_robot
from dharma_utils.config import ConfigError, build

DIFF = replace(ROBOT, kinematics='diff', limits=replace(ROBOT.limits, max_vy=0.0))


def test_defaults_come_from_the_kinematics():
    defaults = FollowerConfig()
    assert defaults.controller == '' and defaults.avoidance_mode == ''
    omni = for_robot(defaults, ROBOT)
    assert (omni.controller, omni.avoidance_mode) == ('holonomic', 'path_shift')
    diff = for_robot(defaults, DIFF)
    assert (diff.controller, diff.avoidance_mode) == ('pure_pursuit', 'reactive')


def test_explicit_values_are_kept():
    chosen = FollowerConfig(controller='stanley', avoidance_mode='off')
    assert for_robot(chosen, DIFF) == chosen
    assert for_robot(chosen, ROBOT) == chosen


def test_path_shift_without_strafing_is_refused():
    with pytest.raises(ConfigError, match='path_shift'):
        for_robot(FollowerConfig(avoidance_mode='path_shift'), DIFF)
    assert for_robot(FollowerConfig(avoidance_mode='path_shift'), ROBOT).avoidance_mode


def test_an_unknown_controller_is_still_refused():
    with pytest.raises(ConfigError, match='controller'):
        build(FollowerConfig, {'controller': 'nope'})
    assert build(FollowerConfig, {'controller': ''}).controller == ''


def test_a_diff_robot_follows_a_route_on_the_defaults():
    config = for_robot(FollowerConfig(require_localization=False), DIFF)
    route = route_of(noisy_route(LOOP), spacing=0.1)
    rig = Rig(route, config, robot=DIFF, controller=config.controller)
    rig.obstacles = person(5.0, 0.7)
    assert rig.follower.start(rig.pose)[0]
    done = rig.run(150.0, until=lambda d: d.report.state in (S.GOAL_REACHED, S.FAILED))
    assert done.report.state is S.GOAL_REACHED, done.report.message
    assert all(abs(c.vy) < 1e-9 for c in rig.commands), 'a diff robot was asked to strafe'
    assert math.hypot(rig.pose.x, rig.pose.y) < 0.5
