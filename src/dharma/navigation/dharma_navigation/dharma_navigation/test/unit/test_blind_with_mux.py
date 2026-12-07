"""The follower's commands pass the control mux unchanged on the L route with a blind rear."""

from __future__ import annotations

import numpy as np
import pytest
from rig import ROBOT, Rig, S, darken, sector_scan
from sim import noisy_route, route_of, step

from dharma_control.core.command import Command as MuxCommand
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import ProtectiveField
from dharma_control.core.scan import ScanData, ScanMonitor
from dharma_navigation.core.config.blind import BlindConfig
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.command import CommandShaper

REAR = (135.0, 225.0)  # a 270 deg scanner sees everything but the rear quarter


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


# open, needs the owner: from rest a strafe passes slow sideways speeds, whose translation is
# checked straight over 8 cm, and the rays at the edge of the blind rear quarter lie beside the
# body, so the mux refuses them; the target the guard checked was faster and passed
GAP = pytest.mark.xfail(strict=True, reason='holonomic strafes at the corner (owner decision)')


@pytest.mark.parametrize('controller', [pytest.param('holonomic', marks=GAP), 'pure_pursuit'])
def test_with_the_mux_in_the_loop_the_l_route_reaches_the_goal(controller):
    """The robot drives only what the mux lets through, as on the robot; it changes nothing."""
    margin = BlindConfig().turn_margin_m
    route = route_of(noisy_route([(0, 0), (3, 0), (3, 3)], noise=0.0))
    config = FollowerConfig(require_localization=False, blind=BlindConfig(turn_margin_m=margin))
    rig = Rig(route, config, controller=controller)
    rig.sectors, rig.unseen = 72, REAR
    field, view = ProtectiveField(ROBOT, FieldConfig(), margin), mux_view()
    changed = []
    assert rig.follower.start(rig.pose)[0]
    for _ in range(int(40.0 / rig.dt)):
        decision = rig.tick(move=False)
        c = decision.command
        if c is not None:
            out = field.limit(MuxCommand(c.vx, c.vy, c.wz), view, remote=False).command
            if (out.vx, out.vy, out.wz) != (c.vx, c.vy, c.wz):
                changed.append((decision.report.state.name, c.vx, c.vy, c.wz))
            rig.pose = step(rig.pose, out.vx, out.vy, out.wz, rig.dt)
        if decision.report.state in (S.GOAL_REACHED, S.OFF_PATH, S.BLOCKED):
            break
    assert rig.state is S.GOAL_REACHED, (rig.pose, rig.decisions[-1].report.message)
    assert not changed, (len(changed), changed[:3])
