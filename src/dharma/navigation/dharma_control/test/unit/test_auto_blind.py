"""AUTO with partial coverage: sectors without data stop only the motion into them."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import FieldState, ProtectiveField
from dharma_control.core.scan import ScanData, ScanMonitor, ScanState, ScanView
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import BlindConfig

ROBOT = RobotProfile()
CFG = FieldConfig(human_speed=0.0)
N = 72
WIDTH = 2 * math.pi / N
CENTRES = -math.pi + (np.arange(N) + 0.5) * WIDTH


def view(seen_deg: float, obstacle: float = 4.0, blind_deg=None) -> ScanView:
    """A fresh scan seeing +-seen_deg around the front (the rear LiDAR silent)."""
    ranges = np.where(np.abs(CENTRES) < math.radians(seen_deg), obstacle, np.nan)
    if blind_deg is not None:
        ranges[np.abs(CENTRES - math.radians(blind_deg)) < WIDTH] = np.nan
    monitor = ScanMonitor('base_link', CFG)
    assert monitor.update(ScanData('base_link', 0.0, -math.pi, WIDTH, 10.0, ranges), 0.0) == ''
    return monitor.view(0.0, 0.0)


def auto(cmd: Command, scan: ScanView, margin: float = 0.10):
    return ProtectiveField(ROBOT, CFG, margin).limit(cmd, scan, remote=False)


REAR_SILENT = view(100.0)


def test_the_turn_margin_defaults_to_ten_centimetres():
    assert BlindConfig().turn_margin_m == pytest.approx(0.10)


def test_auto_drives_forward_with_the_rear_lidar_silent():
    result = auto(Command(0.3, 0.0, 0.0), REAR_SILENT)
    assert REAR_SILENT.state is ScanState.BLIND
    assert result.command == Command(0.3, 0.0, 0.0) and result.state is FieldState.BLIND


def test_auto_never_reverses_or_strafes_into_the_silent_side():
    for cmd in (Command(-0.3, 0.0, 0.0), Command(-0.1, 0.0, 0.0), Command(-0.3, 0.0, -0.5)):
        assert auto(cmd, REAR_SILENT, 0.10).command == ZERO


def test_a_turn_whose_corners_stay_within_the_margin_is_allowed():
    turn = Command(0.0, 0.0, 0.5)
    assert auto(turn, REAR_SILENT, 0.10).command == turn
    arc = Command(0.4, 0.0, 0.5)
    assert auto(arc, REAR_SILENT, 0.10).command == arc


def test_a_turn_whose_corners_go_beyond_the_margin_is_refused():
    assert auto(Command(0.0, 0.0, 0.5), REAR_SILENT, 0.0).command == ZERO
    assert auto(Command(0.0, 0.0, 0.5), REAR_SILENT, 0.01).command == ZERO


def test_a_blind_sector_ahead_still_stops_auto():
    ahead = view(180.0, blind_deg=0.0)
    assert auto(Command(0.3, 0.0, 0.0), ahead).command == ZERO
    assert auto(Command(-0.3, 0.0, 0.0), ahead).command == Command(-0.3, 0.0, 0.0)


def test_seen_obstacles_still_limit_auto_with_a_blind_rear():
    close = view(100.0, obstacle=0.5)
    assert auto(Command(0.3, 0.0, 0.0), close).command == ZERO


def test_a_fully_blind_or_stale_scan_still_stops_auto():
    fully = ScanView(ScanState.BLIND, np.empty((0, 2)), N, 'x', CENTRES, WIDTH)
    assert auto(Command(0.3, 0.0, 0.0), fully).command == ZERO
    unknown = ScanView(ScanState.BLIND, np.empty((0, 2)), blocked=3)  # which sectors: unknown
    assert auto(Command(0.3, 0.0, 0.0), unknown).command == ZERO
    assert (
        auto(Command(0.3, 0.0, 0.0), ScanView(ScanState.STALE, np.empty((0, 2)))).command == ZERO
    )


@pytest.mark.parametrize('speed', [0.001, 0.01, 0.03, 0.05, 0.09])
@pytest.mark.parametrize('margin', [0.10, 0.0])
def test_slow_reversing_into_the_silent_side_is_refused_too(speed, margin):
    """Its braking distance is shorter than the gap to the unseen points; it is refused anyway."""
    for wz in (-1.0, -0.1, 0.0, 0.1, 1.0):
        assert auto(Command(-speed, 0.0, wz), REAR_SILENT, margin).command == ZERO


def test_a_fully_blind_scan_a_little_short_of_a_full_circle_still_stops_auto():
    """A scan short by less than a sector counts as a full circle; all NaN it is fully blind."""
    inc = WIDTH * (1.0 - 0.5 / N)
    monitor = ScanMonitor('base_link', CFG)
    assert monitor.update(ScanData('base_link', 0.0, -math.pi, inc, 10.0, [np.nan] * N), 0.0) == ''
    blind = monitor.view(0.0, 0.0)
    assert blind.state is ScanState.BLIND
    for cmd in (Command(0.0, 0.0, 0.5), Command(0.0, 0.0, 0.2), Command(0.05, 0.0, 0.0)):
        assert auto(cmd, blind).command == ZERO
