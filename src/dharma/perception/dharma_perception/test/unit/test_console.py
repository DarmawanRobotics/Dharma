from __future__ import annotations

from dharma_perception.console import nodes
from dharma_utils.config import build

# What the robot sets (dharma_bringup from the robot file): the defaults name no sensor.
ROBOT_SETS = {'lidar_sector_node': {'input.type': 'pointcloud2', 'input.pointcloud_topic': 'p'}}


def test_console_lists_the_launched_nodes_with_valid_defaults():
    data = nodes()
    names = {n['node'] for n in data['nodes']}
    assert names == {'lidar_sector_node', 'apriltag_throttle', 'aruco_detector_node', 'apriltag'}
    for node in data['nodes']:
        for cls, prefix in node['configs']:
            build(cls, ROBOT_SETS.get(node['node'], {}), prefix)
