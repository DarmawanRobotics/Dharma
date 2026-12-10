"""The known-free rule in the field and the gate; sizes floored at field.min_gap."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dharma_control.core.command import Command
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.field import FieldState, ProtectiveField
from dharma_control.core.gate import Gate
from dharma_control.core.scan import ScanData, ScanState, ScanView
from dharma_utils.robot import Body, Footprint, Limits, RobotProfile
from dharma_utils.safety import KnownFreeConfig, UnseenSpace

ROBOT = RobotProfile(
    footprint=Footprint(front=0.42, rear=0.42, half_width=0.21),
    limits=Limits(max_decel=0.5, max_yaw_accel=0.5, reaction_time=0.5),
)
KF = KnownFreeConfig(enabled=True)
N = 360
INC = 2.0 * math.pi / N
THETA = -math.pi + (np.arange(N) + 0.5) * INC
SLAB = np.where(np.abs(np.cos(THETA)) * 0.5 < 0.267, 0.05, 5.0)  # unseen right beside the body


def view(unseen=SLAB) -> ScanView:
    space = UnseenSpace.of(ROBOT.footprint, -math.pi, INC, unseen, 5.0)
    return ScanView(ScanState.OK, np.empty((0, 2)), unseen=space)


def field(**sizes) -> ProtectiveField:
    return ProtectiveField(ROBOT, FieldConfig(**sizes), known_free=KF)


def test_slides_into_unseen_space_are_capped_in_auto_and_remote():
    for remote in (False, True):
        result = field().limit(Command(0.0, 0.4, 0.0), view(), remote)
        assert result.command.vy == pytest.approx(0.3)
        assert result.state is FieldState.LIMITED
    off = field(unseen_in_remote=False).limit(Command(0.0, 0.4, 0.0), view(), True)
    assert off.command == Command(0.0, 0.4, 0.0)
    avoidance_off = field(in_remote=False).limit(Command(0.0, 0.4, 0.0), view(), True)
    assert avoidance_off.state is FieldState.OFF and avoidance_off.command.vy == 0.4


def test_forward_is_untouched_and_turns_are_slowed_not_stopped():
    f = field()
    assert f.limit(Command(0.7, 0.0, 0.0), view(), False).state is FieldState.CLEAR
    turn = f.limit(Command(0.0, 0.0, 0.8), view(), False).command
    assert 0.0 < turn.wz < 0.4


def test_without_unseen_space_the_field_is_unchanged():
    f = field()
    assert f.limit(
        Command(0.0, 0.4, 0.8), ScanView(ScanState.OK, np.empty((0, 2))), False
    ).state is (FieldState.CLEAR)


def scan(stamp: float, ranges, frame='base_link') -> ScanData:
    return ScanData(frame, stamp, -math.pi, INC, 5.0, np.asarray(ranges, dtype=float))


def fields(stamp: float, ranges, frame='base_link') -> tuple:
    return frame, stamp, -math.pi, INC, np.asarray(ranges, dtype=float), 5.0


def test_the_gate_applies_safety_unseen_only_while_it_is_as_new_as_the_scan():
    gate = Gate(ROBOT, MuxConfig(), FieldConfig(), known_free=KF)
    assert gate.update_scan(scan(10.0, np.full(N, 5.0)), 100.0) == ''
    slide = Command(0.0, 0.4, 0.0)
    out = gate.apply(slide, False, 100.0, 10.0)
    assert out.command == slide and 'no perception/safety_unseen' in gate.unseen.problem
    assert gate.unseen.update(*fields(9.9, SLAB)) == ''
    assert gate.apply(slide, False, 100.0, 10.0).command.vy == pytest.approx(0.3)
    assert gate.unseen.problem == ''
    gate.update_scan(scan(10.7, np.full(N, 5.0)), 100.7)
    assert gate.apply(slide, False, 100.7, 10.7).command == slide  # 0.8 s older: inactive
    assert 'older than the safety scan' in gate.unseen.problem
    assert gate.unseen.update(*fields(10.7, SLAB, frame='odom'))


def test_an_invalid_safety_unseen_is_all_unseen_never_a_stop():
    gate = Gate(ROBOT, MuxConfig(), FieldConfig(), known_free=KF)
    gate.update_scan(scan(10.0, np.full(N, 5.0)), 100.0)
    gate.unseen.update(*fields(10.0, np.full(N, math.nan)))
    out = gate.apply(Command(0.6, 0.0, 0.0), False, 100.0, 10.0)
    assert out.command.vx == pytest.approx(0.3)
    assert out.field is not FieldState.STOP


def test_disabled_known_free_ignores_safety_unseen():
    gate = Gate(ROBOT, MuxConfig(), FieldConfig())
    gate.update_scan(scan(10.0, np.full(N, 5.0)), 100.0)
    gate.unseen.update(*fields(10.0, SLAB))
    assert gate.apply(Command(0.0, 0.4, 0.0), False, 100.0, 10.0).command.vy == 0.4
    assert gate.unseen.problem == ''


def test_sizes_below_min_gap_are_raised_and_reported():
    small = {'margin': 0.05, 'lateral_margin': 0.05, 'yaw_margin': 0.01, 'remote_margin': 0.0}
    f = ProtectiveField(ROBOT, FieldConfig(**small, remote_creep_speed=0.1, min_gap=0.11))
    cfg = f.config
    assert cfg.margin == pytest.approx(0.11) and cfg.lateral_margin == pytest.approx(0.11)
    assert cfg.yaw_margin == pytest.approx(0.01)  # the turn has its own floor (min_yaw_gap)
    assert 0.0 < cfg.remote_margin < 0.11  # with the creep distance the REMOTE stop gap is 0.11
    assert set(f.raised) == {'margin', 'lateral_margin', 'remote_margin'}
    settings = f.settings()
    assert settings['margin'] == pytest.approx(0.11)
    assert settings['raised']['margin'] == [0.05, 0.11]  # what the app set and what is used
    yaw = ProtectiveField(ROBOT, FieldConfig(yaw_margin=0.01, min_yaw_gap=0.03))
    assert yaw.config.yaw_margin == pytest.approx(0.03) and set(yaw.raised) == {'yaw_margin'}
    assert not ProtectiveField(ROBOT, FieldConfig(margin=0.0)).raised


def test_a_curved_command_keeps_the_guard_bar_clear():
    guarded = RobotProfile(
        footprint=Footprint(0.42, 0.42, 0.21),
        body=Body(boxes=(0.44, 0.53, -0.07, 0.07, 0.30, 0.40)),  # a LiDAR guard bar
        limits=Limits(max_decel=0.5, max_yaw_accel=0.5, reaction_time=0.5),
    )
    pole = np.array([[0.75, 0.30]])  # beside the lane straight on, on the guard bar's arc
    cmd = Command(0.3, 0.0, 0.4)
    sizes = FieldConfig(lateral_margin=0.0, margin=0.0)
    plain = ProtectiveField(ROBOT, sizes).apply(cmd, pole, 0.0)
    out = ProtectiveField(guarded, sizes).apply(cmd, pole, 0.0)
    assert plain == cmd and out.speed < 0.29  # only the guard bar's arc meets it
