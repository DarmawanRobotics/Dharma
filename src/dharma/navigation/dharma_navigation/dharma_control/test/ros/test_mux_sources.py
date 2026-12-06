"""S6: docking is its own mux source, and a second cmd_vel publisher is reported."""

from __future__ import annotations

import time

from conftest import twist
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
import pytest

from dharma_utils.testing import Collector

PUBLISHERS = 'control_mux: cmd_vel publishers'


def speeds(msgs) -> set[float]:
    return {round(m.linear.x, 3) for m in msgs}


def test_docking_drives_in_auto_and_navigation_waits_for_it(make_rig):
    rig = make_rig()
    start = len(rig.out.messages)
    rig.stream(rig.dock, twist(0.3), 0.3)
    time.sleep(0.05)
    assert rig.outputs_since(start)[-1].linear.x == pytest.approx(0.3)
    start = len(rig.out.messages)
    end = time.monotonic() + 0.4
    while time.monotonic() < end:
        rig.dock.publish(twist(0.3))
        rig.nav.publish(twist(0.1))
        time.sleep(0.05)
    time.sleep(0.05)
    assert speeds(rig.outputs_since(start)) == {0.3}, 'navigation drove while docking did'


def report(collector) -> DiagnosticStatus | None:
    for array in reversed(collector.messages):
        for status in array.status:
            if status.name == PUBLISHERS:
                return status
    return None


def count(status: DiagnosticStatus) -> str:
    return {kv.key: kv.value for kv in status.values}.get('publishers', '')


def test_a_second_publisher_on_cmd_vel_is_reported(make_rig):
    rig = make_rig()
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics', 10)
    assert rig.wait_status(lambda s: True)
    assert wait_report(diagnostics, lambda s: s.level == DiagnosticStatus.OK and count(s) == '1')
    intruder = rig.helper.create_publisher(Twist, 'cmd_vel', 10)
    assert wait_report(diagnostics, lambda s: s.level == DiagnosticStatus.ERROR)
    assert count(report(diagnostics)) == '2'
    rig.helper.destroy_publisher(intruder)
    assert wait_report(diagnostics, lambda s: s.level == DiagnosticStatus.OK)


def wait_report(collector, cond, timeout: float = 5.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        status = report(collector)
        if status is not None and cond(status):
            return True
        time.sleep(0.05)
    return False
