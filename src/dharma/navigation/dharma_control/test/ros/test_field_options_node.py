"""The narrow-aisle field options in the node: read-only, and the release ramp on cmd_vel."""

from __future__ import annotations

import time

from conftest import N, twist
import pytest
from rclpy.parameter import Parameter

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
