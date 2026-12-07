"""A7: path_follower_node takes its controller and avoidance mode from robot.kinematics."""

from __future__ import annotations

from pathlib import Path

import pytest
from rclpy.parameter import Parameter
from ros_rig import measured_args, measured_robot

from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_utils.config import ConfigError
import dharma_utils.ros.launch as dl

DIFF = [Parameter('robot.kinematics', value='diff'), Parameter('robot.limits.max_vy', value=0.0)]


def effective(node) -> tuple[str, str]:
    return node.follower.controller_name, node.follower.config.avoidance_mode


def test_an_omni_robot_gets_holonomic_and_path_shift(ros):
    node = PathFollowerNode(parameter_overrides=measured_robot())
    try:
        assert effective(node) == ('holonomic', 'path_shift')
        assert type(node.follower.controller).__name__ == 'HolonomicController'
    finally:
        node.destroy_node()


def test_a_diff_robot_gets_pure_pursuit_and_reactive_and_refuses_path_shift(ros):
    node = PathFollowerNode(parameter_overrides=measured_robot() + DIFF)
    try:
        assert effective(node) == ('pure_pursuit', 'reactive')
        assert type(node.follower.controller).__name__ == 'PurePursuitController'
        result = node.set_parameters([Parameter('avoidance_mode', value='path_shift')])[0]
        assert not result.successful and 'path_shift' in result.reason
        assert effective(node) == ('pure_pursuit', 'reactive')
        assert node.set_parameters([Parameter('controller', value='stanley')])[0].successful
        assert effective(node) == ('stanley', 'reactive')
        assert node.set_parameters([Parameter('controller', value='')])[0].successful
        assert effective(node) == ('pure_pursuit', 'reactive')
    finally:
        node.destroy_node()


def test_path_shift_on_a_diff_robot_refuses_to_start(ros):
    params = [*DIFF, Parameter('avoidance_mode', value='path_shift')]
    with pytest.raises(ConfigError, match='path_shift'):
        PathFollowerNode(parameter_overrides=measured_robot() + params)


def test_a_diff_robot_starts_on_the_shipped_parameter_file(ros):
    """Like ros2 launch: the package's navigation_params.yaml, then robot.kinematics=diff."""
    shipped = Path(__file__).parents[2] / 'config' / 'navigation_params.yaml'
    # on Foxy, which does not match '/**/<node>', the copy the launch file would hand the node
    args = ['--ros-args', '--params-file', dl.defaults_file(str(shipped)), *measured_args()]
    args += ['-p', 'robot.kinematics:=diff', '-p', 'robot.limits.max_vy:=0.0']
    node = PathFollowerNode(cli_args=args)
    try:
        assert effective(node) == ('pure_pursuit', 'reactive')
    finally:
        node.destroy_node()
