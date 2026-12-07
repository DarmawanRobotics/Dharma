"""The follower guard refuses every motion into a sector without data that the mux refuses."""

from __future__ import annotations

import itertools
import math

import numpy as np
import pytest
from rig import ROBOT, darken, sector_scan

from dharma_control.core.blind import enters
from dharma_control.core.command import Command as MuxCommand
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import ProtectiveField
from dharma_control.core.scan import ScanData, ScanMonitor
from dharma_navigation.core.config.follower import SafetyConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.guard import MotionGuard
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.core.scan import SectorScanData

BLIND = [(135.0, 225.0), (100.0, 260.0), (45.0, 135.0), (-30.0, 30.0)]
SPEEDS = [-0.4, -0.1, -0.04, -0.01, -0.001, 0.0, 0.001, 0.01, 0.04, 0.1, 0.4]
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


@pytest.mark.parametrize('margin', [0.0, 0.10])
def test_both_refuse_every_reverse_into_a_blind_rear_however_slow(margin):
    """A reverse brakes within the gap to the unseen points below about 0.1 m/s; still refused."""
    guard, unseen, view = views(135.0, 225.0)
    guard.turn_margin = margin
    passed = []
    for vx, wz in itertools.product([s for s in SPEEDS if s < 0.0], TURNS):
        if not enters(ROBOT.footprint, ROBOT.limits, MuxCommand(vx, 0.0, wz), view, margin):
            passed.append(('mux', vx, wz))
        if not guard.sweeps(Command(vx, 0.0, wz), unseen):
            passed.append(('follower', vx, wz))
    assert not passed


def test_both_stop_on_a_fully_blind_scan_a_little_short_of_a_full_circle():
    """Every sector NaN, the scan short of a full circle by half a sector: nothing moves."""
    n = 72
    inc = 2.0 * math.pi / n * (1.0 - 0.5 / n)
    ranges = np.full(n, np.nan)
    monitor = ScanMonitor('base_link', FieldConfig())
    assert monitor.update(ScanData('base_link', 0.0, -math.pi, inc, 8.0, ranges), 0.0) == ''
    field = ProtectiveField(ROBOT, FieldConfig(), 0.10)
    guard = MotionGuard(ROBOT, SafetyConfig(), 0.10)
    view = SectorScanData.of(-math.pi, inc, 8.0, ranges).view(ROBOT.footprint, guard.reach())
    scan = ScanInput.of(view, not view.seen, 0.0)
    moved = []
    for vx, vy, wz in itertools.product(SPEEDS, SPEEDS, TURNS):
        mux = field.limit(MuxCommand(vx, vy, wz), monitor.view(0.0, 0.0), remote=False).command
        follower = guard.scan_limit(Command(vx, vy, wz), scan).command
        if (mux.vx, mux.vy, mux.wz) != (0.0, 0.0, 0.0):
            moved.append(('mux', vx, vy, wz))
        if (follower.vx, follower.vy, follower.wz) != (0.0, 0.0, 0.0):
            moved.append(('follower', vx, vy, wz))
    assert not moved


@pytest.mark.parametrize('blind', [None, (135.0, 225.0)])
def test_both_take_an_infinite_range_as_free(blind):
    """SectorScan.msg: +inf is nothing in range; the mux and the follower both take it as free."""
    data = sector_scan(np.zeros((0, 2)), 72)
    data = SectorScanData.of(data.angle_min, data.angle_increment, 8.0, np.full(72, math.inf))
    if blind is not None:
        data = darken(data, *blind)
    monitor = ScanMonitor('base_link', FieldConfig())
    scan = ScanData('base_link', 0.0, data.angle_min, data.angle_increment, 8.0, data.ranges)
    assert monitor.update(scan, 0.0) == ''
    field = ProtectiveField(ROBOT, FieldConfig(), 0.10)
    guard = MotionGuard(ROBOT, SafetyConfig(), 0.10)
    view = data.view(ROBOT.footprint, guard.reach())
    follower_scan = ScanInput.of(view, not view.seen, 0.0)
    differ = []
    for vx, vy, wz in itertools.product(SPEEDS, SPEEDS, TURNS):
        mux = field.limit(MuxCommand(vx, vy, wz), monitor.view(0.0, 0.0), remote=False).command
        follower = guard.scan_limit(Command(vx, vy, wz), follower_scan).command
        mux_moves = (mux.vx, mux.vy, mux.wz) != (0.0, 0.0, 0.0)
        follower_moves = (follower.vx, follower.vy, follower.wz) != (0.0, 0.0, 0.0)
        still = (vx, vy, wz) == (0.0, 0.0, 0.0)
        if blind is None and not still and not (mux_moves and follower_moves):
            differ.append((vx, vy, wz, mux_moves, follower_moves))
        if blind is not None and follower_moves and not mux_moves:
            differ.append((vx, vy, wz, mux_moves, follower_moves))
    assert not differ
