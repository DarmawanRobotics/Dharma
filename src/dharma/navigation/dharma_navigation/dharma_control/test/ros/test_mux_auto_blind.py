"""AUTO with one of two LiDARs silent: the mux stops only the motion into the silent side."""

from __future__ import annotations

import math
import time

from conftest import N, twist
import pytest

from dharma_interfaces.msg import ControlStatus

REAR_SILENT = [4.0 if abs(i + 0.5 - N / 2) < N * 100 / 360 else math.nan for i in range(N)]


def drive(rig, msg, seconds: float = 0.3) -> list:
    start = len(rig.out.messages)
    rig.stream(rig.nav, msg, seconds)
    time.sleep(0.05)
    out = rig.outputs_since(start)
    assert out
    return out


def rear_silent(rig):
    rig.ranges = list(REAR_SILENT)
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_BLIND)


def test_auto_drives_forward_and_turns_but_never_reverses_into_the_silent_rear(make_rig):
    rig = make_rig()
    rear_silent(rig)
    assert drive(rig, twist(0.3))[-1].linear.x == pytest.approx(0.3)
    assert drive(rig, twist(-0.3))[-1].linear.x == 0.0
    assert drive(rig, twist(wz=0.5))[-1].angular.z == pytest.approx(0.5)


def test_the_turn_margin_parameter_sets_how_far_a_turn_may_swing_into_it(make_rig):
    rig = make_rig(**{'blind.turn_margin_m': 0.0})
    rear_silent(rig)
    assert drive(rig, twist(wz=0.5))[-1].angular.z == 0.0
    assert drive(rig, twist(0.3))[-1].linear.x == pytest.approx(0.3)
