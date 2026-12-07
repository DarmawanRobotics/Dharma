"""S1: the mux moves the robot, so it refuses to start on a robot nobody measured."""

from __future__ import annotations

import pytest
from rclpy.parameter import Parameter

from dharma_control.control_mux_node import ControlMuxNode
from dharma_utils.config import ConfigError
from dharma_utils.robot import MEASURED
from dharma_utils.ros import compat


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def test_the_mux_refuses_an_empty_robot_profile_and_names_every_missing_field(ros):
    with pytest.raises(ConfigError) as error:
        ControlMuxNode()
    for name in MEASURED:
        assert f'robot.{name}:' in str(error.value)


def test_the_mux_names_only_the_field_that_is_still_missing(ros):
    given = [Parameter(f'robot.{n}', value=0.5) for n in MEASURED if n != 'limits.max_decel']
    given = [p if p.name != 'robot.limits.max_vy' else Parameter(p.name, value=0.0) for p in given]
    with pytest.raises(ConfigError) as error:
        ControlMuxNode(parameter_overrides=given)
    assert 'robot.limits.max_decel' in str(error.value)
    assert 'robot.footprint.front' not in str(error.value)
