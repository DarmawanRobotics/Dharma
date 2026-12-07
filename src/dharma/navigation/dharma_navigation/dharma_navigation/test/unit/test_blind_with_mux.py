"""The follower's commands pass the control mux unchanged with a blind rear quarter."""

from __future__ import annotations

import math

import numpy as np
import pytest
from rig import ROBOT, Rig, S, darken, sector_scan
from sim import noisy_route, route_of, step, straight_route
from test_blind_margin import depth, wedge

from dharma_control.core.command import Command as MuxCommand
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import ProtectiveField
from dharma_control.core.scan import ScanData, ScanMonitor
from dharma_navigation.core.config.blind import BlindConfig
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.command import CommandShaper
from dharma_utils.math import Pose2D

REAR = (135.0, 225.0)  # a 270 deg scanner sees everything but the rear quarter
BLIND = wedge(REAR)  # dense points of REAR from the gap beyond the body outward (robot frame)


def mux_view():
    """Return the mux's view of the scan: no obstacles, the rear quarter without data."""
    data = darken(sector_scan(np.zeros((0, 2)), 72), *REAR)
    monitor = ScanMonitor('base_link', FieldConfig())
    scan = ScanData('base_link', 0.0, data.angle_min, data.angle_increment, 8.0, data.ranges)
    assert monitor.update(scan, 0.0) == ''
    return monitor.view(0.0, 0.0)


def test_the_shaper_ends_a_smoothed_sideways_speed_at_exactly_zero():
    """A leftover sideways speed gives the command a leading side the guard never checked."""
    shaper = CommandShaper(ROBOT, FollowerConfig().speed.smoothing)
    for _ in range(20):
        shaper.shape(Command(0.0, 0.2, 0.0), 0.05)
    vy = [shaper.shape(Command(0.3, 0.0, 0.45), 0.05).vy for _ in range(60)]
    assert vy[-1] == 0.0, vy[-1]


def leading_cut(command: MuxCommand) -> float:
    """Return how far (m) the translation of command, straight and not turning, goes into REAR."""
    # stricter than the mux, which follows the arc: a forward arc that turns away passes there
    speed = math.hypot(command.vx, command.vy)
    if speed < 1e-9:
        return 0.0
    lim = ROBOT.limits
    reach = max(lim.reaction_time * speed + speed * speed / (2.0 * lim.max_decel), 0.08)
    ux, uy = command.vx / speed, command.vy / speed
    poses = [Pose2D(ux * d, uy * d, 0.0) for d in np.linspace(0.0, reach, 40)]
    return max(depth(p.inverse().apply(BLIND)) for p in poses)


def through_the_mux(rig: Rig, seconds: float) -> tuple[list, list]:
    """Drive the rig with only what the mux lets through; return (changed, passed) commands."""
    field, view = ProtectiveField(ROBOT, FieldConfig(), BlindConfig().turn_margin_m), mux_view()
    changed, passed = [], []
    assert rig.follower.start(rig.pose)[0]
    for _ in range(int(seconds / rig.dt)):
        decision = rig.tick(move=False)
        c = decision.command
        if c is not None:
            out = field.limit(MuxCommand(c.vx, c.vy, c.wz), view, remote=False).command
            if (out.vx, out.vy, out.wz) != (c.vx, c.vy, c.wz):
                changed.append((decision.report.state.name, c.vx, c.vy, c.wz))
            passed.append(out)
            rig.pose = step(rig.pose, out.vx, out.vy, out.wz, rig.dt)
        if decision.report.state in (S.GOAL_REACHED, S.OFF_PATH, S.BLOCKED):
            break
    return changed, passed


@pytest.mark.parametrize('controller', ['holonomic', 'pure_pursuit'])
def test_with_the_mux_in_the_loop_the_l_route_reaches_the_goal(controller):
    """The robot drives only what the mux lets through, as on the robot; it changes nothing."""
    route = route_of(noisy_route([(0, 0), (3, 0), (3, 3)], noise=0.0))
    rig = Rig(route, FollowerConfig(require_localization=False), controller=controller)
    rig.sectors, rig.unseen = 72, REAR
    changed, passed = through_the_mux(rig, 40.0)
    assert rig.state is S.GOAL_REACHED, (rig.pose, rig.decisions[-1].report.message)
    assert not changed, (len(changed), changed[:3])
    assert max(leading_cut(c) for c in passed) == 0.0  # the side that leads never enters REAR


def test_with_the_mux_in_the_loop_a_holonomic_robot_walks_onto_the_route_and_finishes_it():
    """Beside the route facing across it: it walks on, turns in place, follows to the goal."""
    route = route_of(straight_route(0.0, 4.0))
    config = FollowerConfig(require_localization=False)
    rig = Rig(route, config, pose=Pose2D(1.0, 0.8, -math.pi / 2.0))
    rig.sectors, rig.unseen = 72, REAR
    changed, passed = through_the_mux(rig, 30.0)
    assert any(d.report.state is S.JOINING for d in rig.decisions)
    assert rig.state is S.GOAL_REACHED, (rig.pose, rig.decisions[-1].report.message)
    assert not changed, (len(changed), changed[:3])
    assert max(leading_cut(c) for c in passed) == 0.0
