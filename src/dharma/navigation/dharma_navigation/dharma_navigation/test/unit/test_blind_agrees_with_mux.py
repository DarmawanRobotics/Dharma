"""The follower guard refuses every motion into a sector without data that the mux refuses."""

from __future__ import annotations

import itertools

import numpy as np
import pytest
from rig import ROBOT, darken, sector_scan

from dharma_control.core.blind import enters
from dharma_control.core.command import Command as MuxCommand
from dharma_control.core.config import FieldConfig
from dharma_control.core.scan import ScanData, ScanMonitor
from dharma_navigation.core.config.follower import SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.guard import MotionGuard

BLIND = [(135.0, 225.0), (100.0, 260.0), (45.0, 135.0), (-30.0, 30.0)]
SPEEDS = [-0.4, -0.1, -0.04, 0.0, 0.04, 0.1, 0.4]
TURNS = [-1.0, -0.5, -0.1, 0.0, 0.1, 0.5, 1.0]


def views(start: float, end: float):
    data = darken(sector_scan(np.zeros((0, 2)), 72), start, end)
    guard = MotionGuard(ROBOT, SafetyConfig(), 0.10)
    unseen = data.view(ROBOT.footprint, guard.reach()).unseen
    monitor = ScanMonitor('base_link', FieldConfig())
    scan = ScanData('base_link', 0.0, data.angle_min, data.angle_increment, 8.0, data.ranges)
    assert monitor.update(scan, 0.0) == ''
    return guard, unseen, monitor.view(0.0, 0.0)


@pytest.mark.parametrize('blind', BLIND)
@pytest.mark.parametrize('margin', [0.0, 0.10])
def test_the_follower_refuses_what_the_mux_refuses(blind, margin):
    guard, unseen, view = views(*blind)
    guard.turn_margin = margin
    missed = []
    for vx, vy, wz in itertools.product(SPEEDS, SPEEDS, TURNS):
        mux = enters(ROBOT.footprint, ROBOT.limits, MuxCommand(vx, vy, wz), view, margin)
        if mux and not guard.sweeps(Command(vx, vy, wz), unseen):
            missed.append((vx, vy, wz))
    assert not missed
