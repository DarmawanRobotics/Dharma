"""Watching perception/safety_unseen (known-free rule): missing is a WARN that never slows."""

from __future__ import annotations

from health_rig import QUIET_SYSTEM
from rclpy.parameter import Parameter

from dharma_health.core.checks.base import Level
from dharma_health.core.config import DegradationConfig
from dharma_health.core.report import issue_scale
from dharma_health.core.specs import parse_rules
from dharma_health.health_monitor_node import HealthMonitorNode
from dharma_utils.ros import compat

TOPIC = 'perception/safety_unseen:5:0.5'  # the entry a profile with the known-free rule adds


def test_a_missing_safety_unseen_warns_on_health_status_and_never_stops():
    compat.init()
    overrides = [*QUIET_SYSTEM, Parameter('sensors.topics', value=[TOPIC])]
    node = HealthMonitorNode(namespace='/health_unseen', parameter_overrides=overrides)
    try:
        report = node.evaluate()
        found = {f.name: f for f in report.findings}
        unseen = found['sensor:/health_unseen/perception/safety_unseen']
        assert unseen.level is Level.WARN and 'not published' in unseen.message
        rules = parse_rules(DegradationConfig().rules)
        assert issue_scale(unseen, rules, DegradationConfig().warn_scale) == 1.0
    finally:
        node.destroy_node()
        compat.try_shutdown()
