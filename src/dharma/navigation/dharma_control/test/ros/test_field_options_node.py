"""The narrow-aisle field options in the node: read-only, and the release ramp on cmd_vel."""

from __future__ import annotations

import time

from conftest import N, twist
import pytest
from rclpy.parameter import Parameter

from dharma_utils.testing import wait_for

OPTIONS = {
    'field.arc_extension': 'straight',
    'field.remote_creep_speed': 0.1,
    'field.release_ramp': True,
}


def test_the_options_are_declared_read_only(make_rig):
    rig = make_rig(**OPTIONS)
    for name, value in OPTIONS.items():
        assert rig.mux.get_parameter(name).value == value
        result = rig.mux.set_parameters([Parameter(name, value=value)])[0]
        assert not result.successful  # safety parameters: change them in the file, restart
    assert rig.mux._gate.field.arc.straight and rig.mux._gate.ramp.enabled


def test_after_an_obstacle_clears_navigation_speeds_up_at_max_accel(make_rig):
    """S1: the speed comes back over about max_vx / max_accel, not in one command."""
    rig = make_rig(**{'field.release_ramp': True})
    rig.ranges[N // 2] = 0.6  # straight ahead, inside the stopping distance
    time.sleep(0.3)
    move = twist(0.5)
    start = len(rig.out.messages)
    rig.stream(rig.nav, move, 0.4)
    assert not any(m.linear.x > 0.0 for m in rig.outputs_since(start))  # cut to zero
    rig.ranges[N // 2] = 4.0  # the point is gone
    start = len(rig.out.messages)
    rig.stream(rig.nav, move, 3.0)
    time.sleep(0.05)
    speeds = [m.linear.x for m in rig.outputs_since(start)]
    steps = [b - a for a, b in zip(speeds, speeds[1:])]
    assert max(speeds) == pytest.approx(0.5)
    assert max(steps) <= 0.5 * 0.5  # never all at once: max_accel over up to half a second
    assert len([v for v in speeds if 0.05 < v < 0.45]) >= 5  # it grew back over many commands


def first_speeds(rig, pub, seconds: float) -> list:
    """Stream 0.5 m/s ahead for seconds; return the moving outputs of cmd_vel in order."""
    start = len(rig.out.messages)
    rig.stream(pub, twist(0.5), seconds)
    time.sleep(0.05)
    return [m.linear.x for m in rig.outputs_since(start) if m.linear.x > 0.0]


def test_after_a_mode_switch_the_operator_starts_again_from_standstill(make_rig):
    """The neutral commands that re-arm the handheld keep the mux's zero of the switch."""
    rig = make_rig(**{'field.release_ramp': True})
    handheld = rig.remote['handheld']
    assert rig.mode('remote', 'handheld').success
    assert wait_for(lambda: rig.stream(handheld, twist(), 0.1) or rig.last_status().armed, 3.0)
    speeds = first_speeds(rig, handheld, 0.3)
    assert speeds and speeds[0] <= 0.5 * 0.1 + 1e-6  # one growth step; the branch: all 0.5
    assert max(speeds) < 0.4  # still growing at max_accel 0.5 m/s^2


def test_a_late_command_after_the_watchdog_zero_grows_from_standstill(make_rig):
    rig = make_rig(**{'field.release_ramp': True})
    assert first_speeds(rig, rig.nav, 1.5)[-1] == pytest.approx(0.5)
    time.sleep(2.0)  # navigation silent: the watchdog's zero, the robot stands still
    speeds = first_speeds(rig, rig.nav, 0.2)
    assert speeds and speeds[0] <= 0.5 * 0.1 + 1e-6  # the branch: 0.5 m/s^2 for 2 s, all 0.5
