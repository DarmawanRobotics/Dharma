"""The mux publishes cmd_vel as the message type the driver takes (robot.driver.cmd_vel_type)."""

from __future__ import annotations

import time

from conftest import twist
from geometry_msgs.msg import TwistStamped
import pytest

from dharma_utils.testing import wait_for

STAMPED = {'robot.driver.cmd_vel_type': 'twist_stamped'}


def moving(msgs) -> list:
    return [m for m in msgs if abs(m.twist.linear.x) > 1e-6 or abs(m.twist.angular.z) > 1e-6]


def test_twist_stamped_commands_carry_stamp_and_base_frame(make_rig):
    rig = make_rig(out_type=TwistStamped, **STAMPED)
    start = len(rig.out.messages)
    rig.stream(rig.nav, twist(0.3), 0.3)
    assert wait_for(lambda: moving(rig.out.messages[start:]), 2.0)
    last = rig.out.messages[-1]
    assert last.twist.linear.x == pytest.approx(0.3)
    assert last.header.frame_id == 'base_link'
    assert last.header.stamp.sec > 0


def test_twist_stamped_zeros_on_estop_and_shutdown(make_rig):
    rig = make_rig(out_type=TwistStamped, **STAMPED)
    rig.call(rig.engage)
    start = len(rig.out.messages)
    time.sleep(0.5)
    held = rig.out.messages[start:]
    assert len(held) >= 4 and not moving(held)  # hold stream at estop_hold_hz
    start = len(rig.out.messages)
    rig.mux.run_shutdown_hooks()
    assert wait_for(lambda: len(rig.out.messages) - start >= 3, 2.0)
    assert not moving(rig.out.messages[start:])


def test_twist_is_the_default(make_rig):
    rig = make_rig()
    rig.stream(rig.nav, twist(0.3), 0.3)
    assert wait_for(lambda: rig.out.messages and rig.out.messages[-1].linear.x > 0.29, 2.0)
    start = len(rig.out.messages)
    rig.mux.run_shutdown_hooks()
    assert wait_for(lambda: len(rig.out.messages) - start >= 3, 2.0)
