"""health_monitor_node: odometry.topic, else robot.odometry.topic, else the driver odom."""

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
