"""The mux with field.pivot_hold: live parameters, a turn in place held from the odom TF."""

from __future__ import annotations

import time

from conftest import twist
import pytest
from rclpy.parameter import Parameter

from dharma_control.core.hold import HoldConfig
from dharma_utils.math import Pose2D
from dharma_utils.ros.tf import TfPublisher
from dharma_utils.testing import wait_for

PREFIX = 'field.pivot_hold.'
HOLD = {f'{PREFIX}enabled': True, f'{PREFIX}feedforward': 0.0}  # feedback alone: 1.0 per m


class Odom:
    """Broadcast odom -> base_link at 20 Hz from the helper node, the base at x on the axis."""

    def __init__(self, rig):
        self.x, self.on = 0.0, True
        self.tf = TfPublisher(rig.helper)
        rig.helper.create_timer(0.05, self.send)

    def send(self):
        if self.on:
            self.tf.send(Pose2D(self.x, 0.0, 0.0).to_matrix(), 'odom', 'base_link')


def drive(rig, pub, msg, seconds: float = 0.4):
    start = len(rig.out.messages)
    rig.stream(pub, msg, seconds)
    time.sleep(0.05)
    return rig.outputs_since(start)[-1]


def remote(rig):
    """Switch to the handheld source and re-arm it with neutral commands."""
    rig.mode('remote', 'handheld')
    pub = rig.remote['handheld']
    assert wait_for(lambda: rig.stream(pub, twist(), 0.1) or rig.last_status().armed, 3.0)
    return pub


def tf_readers(rig) -> int:
    return rig.helper.count_subscribers('/tf')


def test_the_hold_parameters_are_declared_and_changeable_while_running(make_rig):
    rig = make_rig()
    defaults = HoldConfig()
    for name in ('enabled', 'gain', 'max_speed', 'feedforward', 'max_age_sec', 'max_offset'):
        assert rig.mux.get_parameter(PREFIX + name).value == getattr(defaults, name)
    assert wait_for(lambda: tf_readers(rig) == 0, 3.0)  # off: the mux reads no TF at all
    changed = {'enabled': True, 'gain': 0.8, 'max_speed': 0.12, 'feedforward': 0.7}
    changed.update(max_age_sec=0.4, max_offset=0.25)
    for name, value in changed.items():
        assert rig.mux.set_parameters([Parameter(PREFIX + name, value=value)])[0].successful
    assert rig.mux._gate.field.config.pivot_hold == HoldConfig(**changed)
    assert wait_for(lambda: tf_readers(rig) == 1, 3.0)  # switched on: the TF listener
    refused = rig.mux.set_parameters([Parameter(f'{PREFIX}gain', value=9.0)])[0]
    assert not refused.successful and rig.mux._gate.field.config.pivot_hold.gain == 0.8
    off = Parameter(f'{PREFIX}enabled', value=False)
    assert rig.mux.set_parameters([off])[0].successful
    assert wait_for(lambda: tf_readers(rig) == 0, 3.0)  # and let go once off


def test_a_turn_in_place_is_held_from_the_odom_tf_in_remote_and_auto(make_rig):
    rig = make_rig(**HOLD)
    odom = Odom(rig)
    assert wait_for(lambda: rig.mux.tf.lookup('odom', 'base_link') is not None, 3.0)
    pub = remote(rig)
    first = drive(rig, pub, twist(wz=0.6))  # anchored at x = 0
    assert first.linear.x == pytest.approx(0.0, abs=1e-3)
    odom.x = 0.05  # the body crept ahead
    out = drive(rig, pub, twist(wz=0.6))
    assert out.linear.x == pytest.approx(-0.05, abs=0.01) and out.angular.z == pytest.approx(0.6)
    assert abs(out.linear.y) < 0.01
    moving = drive(rig, pub, twist(0.1, wz=0.6))  # a translation: as sent
    assert moving.linear.x == pytest.approx(0.1) and moving.angular.z == pytest.approx(0.6)
    rig.mode('auto')  # its zero ends the turn: navigation's turn anchors anew
    assert drive(rig, rig.nav, twist(wz=-0.6)).linear.x == pytest.approx(0.0, abs=1e-3)
    odom.x = 0.0
    held = drive(rig, rig.nav, twist(wz=-0.6))
    assert held.linear.x == pytest.approx(0.05, abs=0.01) and held.angular.z == -0.6
    odom.on = False  # odometry lost: after max_age_sec the plain turn
    time.sleep(0.5)
    plain = drive(rig, rig.nav, twist(wz=-0.6))
    assert plain.linear.x == 0.0 and plain.linear.y == 0.0 and plain.angular.z == -0.6


def test_off_by_default_the_turn_goes_as_sent(make_rig):
    rig = make_rig()
    odom = Odom(rig)
    pub = remote(rig)
    drive(rig, pub, twist(wz=0.6))
    odom.x = 0.1
    out = drive(rig, pub, twist(wz=0.6))
    assert out.linear.x == 0.0 and out.linear.y == 0.0 and out.angular.z == pytest.approx(0.6)
