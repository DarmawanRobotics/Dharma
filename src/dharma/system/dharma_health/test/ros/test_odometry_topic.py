"""health_monitor_node: the watched odometry topic, and the robot file's opt-out of it."""

from __future__ import annotations

import pytest
from rclpy.parameter import Parameter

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


def unwatched_findings(capfd, *overrides: Parameter) -> tuple[list[str], set[str]]:
    """Return the warning lines at start and the finding names with robot.odometry.watch false."""
    compat.init()
    params = [Parameter('driver.enabled', value=False), Parameter('tf.enabled', value=False)]
    params.append(Parameter('robot.odometry.watch', value=False))
    node = HealthMonitorNode(
        namespace='/health_unwatched', parameter_overrides=[*params, *overrides]
    )
    try:
        lines = capfd.readouterr().err.splitlines()
        warned = [ln for ln in lines if '[WARN]' in ln and 'robot.odometry.watch is false' in ln]
        return warned, {f.name for f in node.evaluate().findings}
    finally:
        node.destroy_node()
        compat.try_shutdown()


def test_an_unwatched_odometry_warns_while_it_runs(capfd):
    """watch: false and no rate: no rate rule, so health/status stays at WARN."""
    warned, names = unwatched_findings(capfd)
    assert warned and 'odometry:unwatched' in names


def test_an_opt_out_that_is_still_watched_does_not_warn(capfd):
    """watch: false with a topic and a rate: health watches the odometry, no advisory."""
    warned, names = unwatched_findings(capfd, Parameter('robot.odometry.rate_hz', value=10.0))
    assert not warned and 'odometry:unwatched' not in names
