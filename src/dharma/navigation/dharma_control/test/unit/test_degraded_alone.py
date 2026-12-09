"""The mux on a degraded field by itself, with health's speed scale at 1 (dharma_health)."""

from __future__ import annotations

import math

import numpy as np

from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.field import FieldState
from dharma_control.core.gate import Gate
from dharma_control.core.scan import ScanData
from dharma_utils.robot import RobotProfile

N = 72
ROBOT = RobotProfile()
CLEAR = np.full(N, 4.0)


def gate(ranges, stamp: float, health: float, in_remote: bool = True) -> Gate:
    """Return a gate with use_health_limit, health's scale and one scan received at 10 s."""
    g = Gate(ROBOT, MuxConfig(use_health_limit=True), FieldConfig(in_remote=in_remote))
    g.update_scan(ScanData('base_link', stamp, -math.pi, 2 * math.pi / N, 4.0, ranges), 10.0)
    g.health.update(health, now=10.0)
    return g


def fastest(cmd: Command) -> float:
    """Return the speed (m/s) of the fastest point of the body."""
    return cmd.speed + abs(cmd.wz) * ROBOT.footprint.circumscribed_radius


def test_a_late_scan_is_held_by_the_mux_alone():
    """Health keeps 1 on STALE: AUTO stops, REMOTE goes on at the degraded speed."""
    cmd = Command(0.5, 0.0, 0.5)
    for in_remote in (True, False):
        g = gate(CLEAR, stamp=9.4, health=1.0, in_remote=in_remote)  # 0.6 s old, as on the S10
        auto = g.apply(cmd, remote=False, received_now=10.0, now=10.0)
        assert auto.field is FieldState.STALE and auto.command == ZERO
        remote = g.apply(cmd, remote=True, received_now=10.0, now=10.0)
        assert remote.field is FieldState.STALE
        creep = fastest(remote.command)  # REMOTE is never held by a late scan alone
        assert 0.0 < creep <= FieldConfig().remote_degraded_speed + 1e-9


def test_a_partly_blind_scan_lets_auto_drive_away_so_health_holds_it():
    """BLIND keeps health's 0: alone, the mux lets AUTO drive away from the unseen side."""
    ranges = CLEAR.copy()
    ranges[:9] = ranges[-9:] = 0.0  # no data from the rear 90 deg
    cmd = Command(0.5, 0.0, 0.0)
    alone = gate(ranges, stamp=10.0, health=1.0).apply(cmd, False, 10.0, 10.0)
    assert alone.field is FieldState.BLIND and alone.command.vx > 0.0
    held = gate(ranges, stamp=10.0, health=0.0).apply(cmd, False, 10.0, 10.0)
    assert held.command == ZERO


def test_health_holds_auto_but_not_remote():
    """Owner: health's 0 stops AUTO; REMOTE drives on unless mux.health_in_remote."""
    cmd = Command(0.5, 0.0, 0.0)
    g = gate(CLEAR, stamp=10.0, health=0.0)
    assert g.apply(cmd, remote=False, received_now=10.0, now=10.0).command == ZERO
    assert g.apply(cmd, remote=True, received_now=10.0, now=10.0).command.vx > 0.0
    strict = Gate(ROBOT, MuxConfig(use_health_limit=True, health_in_remote=True), FieldConfig())
    strict.update_scan(ScanData('base_link', 10.0, -math.pi, 2 * math.pi / N, 4.0, CLEAR), 10.0)
    strict.health.update(0.0, now=10.0)
    assert strict.apply(cmd, remote=True, received_now=10.0, now=10.0).command == ZERO
