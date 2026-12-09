"""REMOTE obstacle avoidance (field.in_remote) switched while running, robots without rear view."""

from __future__ import annotations

import math
import time

from conftest import N, twist
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import pytest
from rclpy.parameter import Parameter

from dharma_utils.testing import Collector, wait_for

AVOIDANCE = 'control_mux: remote obstacle avoidance'


def drive(rig, pub, msg, seconds: float = 0.3) -> list:
    start = len(rig.out.messages)
    rig.stream(pub, msg, seconds)
    time.sleep(0.05)
    return rig.outputs_since(start)


def rearm(rig, pub):
    """Send neutral commands until the active source may drive again."""
    assert wait_for(lambda: rig.stream(pub, twist(), 0.1) or rig.last_status().armed, 3.0)


def avoidance(collector: Collector):
    """Return the newest REMOTE obstacle avoidance status on diagnostics, or None."""
    for msg in reversed(list(collector.messages)):
        for status in msg.status:
            if status.name == AVOIDANCE:
                return status
    return None


def reports(collector: Collector) -> int:
    """Return how many diagnostics messages carried the avoidance status."""
    return sum(any(s.name == AVOIDANCE for s in m.status) for m in list(collector.messages))


def set_avoidance(rig, on: bool):
    result = rig.mux.set_parameters([Parameter('field.in_remote', value=on)])[0]
    assert result.successful, result.reason


def remote(rig):
    rig.mode('remote', 'handheld')
    rearm(rig, rig.remote['handheld'])
    return rig.remote['handheld']


def test_avoidance_off_ignores_the_scan_in_remote_only(make_rig):
    rig = make_rig()
    rig.ranges[N // 2] = 0.5  # obstacle straight ahead
    time.sleep(0.3)
    pub = remote(rig)
    assert drive(rig, pub, twist(0.3))[-1].linear.x == 0.0
    set_avoidance(rig, False)
    assert drive(rig, pub, twist(0.3))[-1].linear.x == pytest.approx(0.3)
    rig.mode('auto')
    assert drive(rig, rig.nav, twist(0.3))[-1].linear.x == 0.0  # AUTO keeps its field
    set_avoidance(rig, True)
    pub = remote(rig)
    assert drive(rig, pub, twist(0.3))[-1].linear.x == 0.0


def test_avoidance_off_ignores_blind_sectors_but_keeps_the_creep_cap(make_rig):
    rig = make_rig(**{'field.remote_unseen_hold': True})  # S9: on, unseen sectors hold
    rig.ranges = [4.0 if abs(i + 0.5 - N / 2) < N * 100 / 360 else math.nan for i in range(N)]
    time.sleep(0.3)  # the rear LiDAR is silent: a robot without rear coverage
    pub = remote(rig)
    assert drive(rig, pub, twist(-0.5))[-1].linear.x == 0.0
    assert drive(rig, pub, twist(wz=0.5))[-1].angular.z == 0.0
    set_avoidance(rig, False)
    assert drive(rig, pub, twist(-0.5))[-1].linear.x == pytest.approx(-0.15, abs=1e-3)
    assert drive(rig, pub, twist(wz=0.5))[-1].angular.z > 0.0


def test_avoidance_off_keeps_the_estop(make_rig):
    rig = make_rig(**{'field.in_remote': False})
    pub = remote(rig)
    rig.call(rig.engage)
    assert rig.wait_status(lambda s: s.estop)
    assert drive(rig, pub, twist(0.3))[-1].linear.x == 0.0


def test_avoidance_off_is_a_lasting_warning_and_every_change_is_logged(make_rig):
    rig = make_rig()
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics', 10)
    warnings = []
    log_warning = rig.mux.log.warning
    rig.mux.log.warning = lambda message, **kw: (
        warnings.append(message) or log_warning(message, **kw)
    )
    assert wait_for(lambda: avoidance(diagnostics) is not None, 5.0)
    assert avoidance(diagnostics).level == DiagnosticStatus.OK
    set_avoidance(rig, False)
    assert len(warnings) == 1 and 'off' in warnings[0]
    assert wait_for(lambda: avoidance(diagnostics).level == DiagnosticStatus.WARN, 3.0)
    count = reports(diagnostics)
    assert wait_for(lambda: reports(diagnostics) > count + 2, 5.0)
    assert avoidance(diagnostics).level == DiagnosticStatus.WARN  # repeated, not once
    set_avoidance(rig, True)
    assert len(warnings) == 2 and 'on' in warnings[1]
    assert wait_for(lambda: avoidance(diagnostics).level == DiagnosticStatus.OK, 3.0)


def test_avoidance_off_at_start_warns_at_once(make_rig):
    rig = make_rig(ready=False, **{'field.in_remote': False})
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics', 10)
    found = wait_for(lambda: avoidance(diagnostics) is not None, 5.0)
    assert found and avoidance(diagnostics).level == DiagnosticStatus.WARN
