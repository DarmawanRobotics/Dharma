"""lidar_sector reads its LiDAR and depth clouds newest-only: never a cloud a queue made old."""

from __future__ import annotations

import pytest
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, ReliabilityPolicy

from dharma_perception.lidar_sector_node import LidarSectorNode
from dharma_utils.ros import compat

INPUTS = {  # livox_custom subscribes on the same line, when livox_ros_driver2 is installed
    'pointcloud2': ('/test/points', {}),
    'laserscan': ('/test/scan', {'front.k': 1, 'safety.k': 1}),  # one point per ray
}


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


@pytest.mark.parametrize('kind', sorted(INPUTS))
def test_the_clouds_keep_only_the_newest(ros, kind):
    topic, extra = INPUTS[kind]
    params = {
        'input.type': kind,
        'input.pointcloud_topic': topic,
        'depth.enabled': True,
        'depth.topic': '/test/depth',
        **extra,
    }
    node = LidarSectorNode(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    try:
        inputs = {s.topic_name: s.qos_profile for s in node.subscriptions}
        for name in (topic, '/test/depth'):
            qos = inputs[name]
            assert (qos.depth, qos.history) == (1, HistoryPolicy.KEEP_LAST), name
            assert qos.reliability == ReliabilityPolicy.BEST_EFFORT, name  # any publisher
    finally:
        node.destroy_node()
