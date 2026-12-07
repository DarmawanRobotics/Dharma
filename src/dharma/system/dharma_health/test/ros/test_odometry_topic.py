"""health_monitor_node: the watched odometry topic, and the robot file's opt-out of it."""

from __future__ import annotations

import pytest
from rclpy.parameter import Parameter

from dharma_health.core.checks.base import Level
from dharma_health.health_monitor_node import HealthMonitorNode
from dharma_utils.ros import compat

NS = '/health_odom_topic'


def watched(*overrides: Parameter) -> str | None:
    """Return the odometry topic the node watches with these parameters; None: no check."""
    compat.init()
    params = [Parameter('driver.enabled', value=False), Parameter('tf.enabled', value=False)]
    node = HealthMonitorNode(namespace=NS, parameter_overrides=[*params, *overrides])
    try:
        return node.odometry_check.topic if node.odometry_check else None
    finally:
        node.destroy_node()
        compat.try_shutdown()


SOURCE = Parameter('robot.odometry.topic', value='/lio/odom')
OVERRIDE = Parameter('odometry.topic', value='/x/odom')


@pytest.mark.parametrize(
    ('overrides', 'topic'),
    [
        ((), '/robot/odom'),  # the driver's odom under robot.driver.namespace
        ((SOURCE,), '/lio/odom'),  # the estimator's odometry before the driver's
        ((SOURCE, OVERRIDE), '/x/odom'),  # odometry.topic before both
        ((Parameter('robot.odometry.topic', value='lio/odom'),), f'{NS}/lio/odom'),
        ((Parameter('robot.driver.odom_topic', value=''),), None),  # nothing to watch
        ((SOURCE, Parameter('odometry.enabled', value=False)), None),
    ],
)
def test_odometry_topic_precedence(overrides, topic):
    assert watched(*overrides) == topic


def test_an_unwatched_odometry_warns_while_it_runs(capfd):
    """robot.odometry.watch: false, the robot file's opt-out, keeps health/status at WARN."""
    compat.init()
    overrides = [Parameter('driver.enabled', value=False), Parameter('tf.enabled', value=False)]
    overrides.append(Parameter('robot.odometry.watch', value=False))
    node = HealthMonitorNode(namespace='/health_unwatched', parameter_overrides=overrides)
    try:
        lines = capfd.readouterr().err.splitlines()
        assert any('[WARN]' in line and 'robot.odometry.watch is false' in line for line in lines)
        report = node.evaluate()
        assert report.level >= Level.WARN
        assert 'odometry:unwatched' in {f.name for f in report.findings}
    finally:
        node.destroy_node()
        compat.try_shutdown()
