"""The mux with the known-free rule: slides into unseen space capped, WARN without it."""

from __future__ import annotations

import math
import time

from conftest import N, twist
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import pytest

from dharma_interfaces.msg import SectorScan
from dharma_utils.testing import Collector, wait_for

NAME = 'control_mux: known-free rule'
BESIDE = [abs(math.cos(-math.pi + (i + 0.5) * 2 * math.pi / N)) < 0.5 for i in range(N)]


def unseen_publisher(rig, ranges, listened: bool = True):
    """Publish safety_unseen with each safety scan's layout and a fresh stamp at 10 Hz."""
    pub = rig.helper.create_publisher(SectorScan, 'perception/safety_unseen', 10)

    def publish():
        msg = SectorScan()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = rig.helper.get_clock().now().to_msg()
        msg.angle_min, msg.angle_increment, msg.range_max = -math.pi, 2 * math.pi / N, 4.0
        msg.ranges = [float(r) for r in ranges]
        pub.publish(msg)

    rig.helper.create_timer(0.1, publish)
    assert not listened or wait_for(lambda: pub.get_subscription_count() > 0, 5.0)


def last_vy(rig, vy: float) -> float:
    start = len(rig.out.messages)
    rig.stream(rig.nav, twist(vy=vy), 0.4)
    time.sleep(0.05)
    return rig.outputs_since(start)[-1].linear.y


def level(diagnostics) -> bytes | None:
    for msg in reversed(diagnostics.messages):
        for status in msg.status:
            if status.name.endswith(NAME):
                return status.level
    return None


def test_without_safety_unseen_the_rule_is_inactive_and_warns(make_rig):
    rig = make_rig(**{'known_free.enabled': True})
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics', 10)
    assert last_vy(rig, 0.4) == pytest.approx(0.4)  # not a stop: the rule is off
    assert wait_for(lambda: level(diagnostics) == DiagnosticStatus.WARN, 3.0)


def test_a_slide_into_unseen_space_is_capped_and_the_rule_reports_ok(make_rig):
    rig = make_rig(**{'known_free.enabled': True, 'known_free.unseen_speed': 0.2})
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics', 10)
    unseen_publisher(rig, [0.05 if b else 4.0 for b in BESIDE])
    assert wait_for(lambda: level(diagnostics) == DiagnosticStatus.OK, 3.0)
    assert last_vy(rig, 0.4) == pytest.approx(0.2, abs=1e-3)
    start = len(rig.out.messages)
    rig.stream(rig.nav, twist(0.3), 0.4)
    assert rig.outputs_since(start)[-1].linear.x == pytest.approx(0.3)  # forward: untouched


def test_off_by_default_safety_unseen_changes_nothing(make_rig):
    rig = make_rig()
    unseen_publisher(rig, [0.05] * N, listened=False)  # the mux does not subscribe
    time.sleep(0.3)
    assert last_vy(rig, 0.4) == pytest.approx(0.4)


def test_an_invalid_safety_unseen_caps_everywhere_and_warns_never_stops(make_rig):
    rig = make_rig(**{'known_free.enabled': True, 'known_free.unseen_speed': 0.2})
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics', 10)
    unseen_publisher(rig, [math.nan] * N)
    assert wait_for(lambda: level(diagnostics) == DiagnosticStatus.WARN, 3.0)
    start = len(rig.out.messages)
    rig.stream(rig.nav, twist(0.4), 0.4)
    assert rig.outputs_since(start)[-1].linear.x == pytest.approx(0.2, abs=1e-3)  # not a stop
