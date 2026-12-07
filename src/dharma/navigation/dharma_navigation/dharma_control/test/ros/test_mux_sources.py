"""S6: docking is its own mux source, and a second cmd_vel publisher is reported."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import MagicMock

from conftest import twist
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
from mux_robot import measured_robot
import pytest
import rclpy
import rclpy.clock
from rclpy.executors import SingleThreadedExecutor

from dharma_control.control_mux_node import ControlMuxNode
from dharma_control.core.arbiter import Arbiter
from dharma_control.core.config import MuxConfig
from dharma_control.utils.sources import SourceWatch
from dharma_utils.config import build
from dharma_utils.ros import compat
from dharma_utils.testing import Collector, Spinner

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


def test_control_status_names_docking_while_it_drives(make_rig):
    """S6: control/status names the docking source while docking drives, and only then."""
    rig = make_rig()
    assert rig.wait_status(lambda s: s.docking_source == '')
    rig.stream(rig.dock, twist(0.3), 0.3)
    assert rig.wait_status(lambda s: s.docking_source == 'docking')
    assert rig.wait_status(lambda s: s.docking_source == '')  # docking went silent
    rig.stream(rig.nav, twist(0.1), 0.3)
    assert rig.last_status().docking_source == ''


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


def foxy_resolve(node, name: str, *, only_expand: bool = False) -> str:
    """Resolve a topic name like compat does on Foxy: expanded, without remapping."""
    from rclpy.expand_topic_name import expand_topic_name

    return expand_topic_name(name, node.get_name(), node.get_namespace())


def test_a_second_publisher_on_a_remapped_cmd_vel_is_reported(monkeypatch):
    monkeypatch.setattr(compat, 'resolve_topic_name', foxy_resolve)
    compat.init()
    args = ['--ros-args', '-r', 'cmd_vel:=base/cmd_vel']
    mux = ControlMuxNode(cli_args=args, parameter_overrides=measured_robot())
    helper = rclpy.create_node('control_test_remap_helper')
    diagnostics = Collector(helper, DiagnosticArray, 'diagnostics', 10)
    executor = SingleThreadedExecutor()
    executor.add_node(mux)
    executor.add_node(helper)
    spinner = Spinner(executor)
    try:
        intruder = helper.create_publisher(Twist, 'base/cmd_vel', 10)
        assert wait_report(diagnostics, lambda s: s.level == DiagnosticStatus.ERROR)
        status = report(diagnostics)
        values = {kv.key: kv.value for kv in status.values}
        assert values == {'topic': '/base/cmd_vel', 'publishers': '2'}
        helper.destroy_publisher(intruder)
    finally:
        spinner.stop()
        helper.destroy_node()
        mux.destroy_node()
        compat.try_shutdown()


class FakeNode:
    """Just enough of a node for SourceWatch: no publisher at all on cmd_vel."""

    def __init__(self):
        self.published = []

    def count_publishers(self, topic: str) -> int:
        return 0

    def create_publisher(self, *args):
        return SimpleNamespace(publish=self.published.append)

    def get_clock(self):
        return rclpy.clock.Clock()


def test_no_publisher_on_cmd_vel_is_an_error_not_mux_only():
    node, log = FakeNode(), MagicMock()
    pub = SimpleNamespace(topic_name='/cmd_vel')
    watch = SourceWatch(node, log, Arbiter(build(MuxConfig, {}), 0.0), pub)
    watch.check_publishers()
    assert node.published[-1].status[0].level == DiagnosticStatus.ERROR
    log.error.assert_called_once()
    log.info.assert_not_called()
