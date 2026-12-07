"""lidar_sector_node refuses to start on a configuration it cannot run with."""

from __future__ import annotations

import pytest
from rclpy.parameter import Parameter

from dharma_perception.lidar_sector_node import LidarSectorNode
from dharma_utils.config import ConfigError
from dharma_utils.ros import compat


def test_an_unset_input_refuses_to_start_naming_the_value():
    """No sensor in the defaults: without input.type the node says what the robot must set."""
    compat.init()
    try:
        with pytest.raises(ConfigError, match=r'input\.type is not set'):
            LidarSectorNode()
        with pytest.raises(ConfigError, match=r'input\.livox_topic is not set'):
            LidarSectorNode(parameter_overrides=[Parameter('input.type', value='livox_custom')])
    finally:
        compat.try_shutdown()


def test_invalid_configuration_refuses_to_start():
    """A bad safety value (inverted range limits) is rejected at start."""
    compat.init()
    try:
        with pytest.raises(Exception, match='range_min'):
            LidarSectorNode(
                parameter_overrides=[
                    Parameter('safety.range_min', value=5.0),
                    Parameter('safety.range_max', value=4.0),
                ]
            )
    finally:
        compat.try_shutdown()


def test_unknown_input_type_refuses_to_start():
    """An input type no installed adapter provides is rejected at start, naming the known ones."""
    compat.init()
    try:
        with pytest.raises(ConfigError, match=r'velodyne_xyz.*livox_custom.*pointcloud2'):
            LidarSectorNode(
                parameter_overrides=[
                    Parameter('input.type', value='velodyne_xyz'),
                    Parameter('input.pointcloud_topic', value='points'),
                ]
            )
    finally:
        compat.try_shutdown()
