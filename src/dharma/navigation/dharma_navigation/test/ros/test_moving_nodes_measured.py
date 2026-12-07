"""S1: the path follower and docking move the robot; on an unmeasured robot they do not start."""

from __future__ import annotations

import pytest

from dharma_navigation.docking_node import DockingNode
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_utils.config import ConfigError
from dharma_utils.robot import MEASURED


@pytest.mark.parametrize('node_type', [PathFollowerNode, DockingNode])
def test_an_empty_robot_profile_stops_the_node_and_names_every_missing_field(ros, node_type):
    with pytest.raises(ConfigError) as error:
        node_type()
    for name in MEASURED:
        assert f'robot.{name}:' in str(error.value)
