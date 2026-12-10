from __future__ import annotations

import pytest
from rclpy.parameter import Parameter

from dharma_utils.config import ConfigError
from dharma_utils.robot import MEASURED
from dharma_utils.ros import DharmaNode, compat

MEASURED_VALUES = {
    'base_height': 0.3,
    'footprint.front': 0.5,
    'footprint.rear': 0.3,
    'footprint.half_width': 0.25,
    'limits.max_vx': 1.0,
    'limits.max_vy': 0.0,
    'limits.max_wz': 1.0,
    'limits.max_accel': 0.5,
    'limits.max_decel': 0.8,
    'limits.max_yaw_accel': 1.5,
    'limits.reaction_time': 0.2,
}


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def node_with(name: str, values: dict) -> DharmaNode:
    overrides = [Parameter(f'robot.{k}', value=v) for k, v in values.items()]
    return DharmaNode(name, parameter_overrides=overrides)


def test_the_profile_knows_which_robot_parameters_were_given(ros):
    node = node_with('given_probe', {'footprint.front': 0.5, 'kinematics': 'omni'})
    try:
        robot = node.declare_robot()
        assert robot.value.given == frozenset(['footprint.front', 'kinematics'])
    finally:
        node.destroy_node()


def test_an_empty_robot_file_stops_a_node_that_moves_the_robot(ros):
    node = node_with('mover_empty', {})
    try:
        with pytest.raises(ConfigError) as error:
            node.declare_robot(measured=True)
        message = str(error.value)
        for name in MEASURED:
            assert f'robot.{name}' in message
    finally:
        node.destroy_node()


def test_one_missing_field_is_named_alone(ros):
    values = {k: v for k, v in MEASURED_VALUES.items() if k != 'limits.max_decel'}
    node = node_with('mover_partial', values)
    try:
        with pytest.raises(ConfigError) as error:
            node.declare_robot(measured=True)
        assert [p.split(':')[0] for p in error.value.problems] == ['robot.limits.max_decel']
    finally:
        node.destroy_node()


def test_a_measured_robot_starts(ros):
    node = node_with('mover_measured', MEASURED_VALUES)
    try:
        robot = node.declare_robot(measured=True)
        assert robot.footprint.front == pytest.approx(0.5)
        assert node.declare_robot(measured=True) is robot
    finally:
        node.destroy_node()


def test_a_display_node_runs_on_placeholders(ros):
    node = node_with('display_only', {})
    try:
        assert node.declare_robot().footprint.front == pytest.approx(0.4)
        with pytest.raises(ConfigError):  # a later strict call still checks
            node.declare_robot(measured=True)
    finally:
        node.destroy_node()


def test_body_boxes_take_floats_and_integers_and_reach_the_footprint(ros):
    for boxes in ([0.44, 0.53, -0.07, 0.07, 0.30, 0.40], [0, 1, -1, 1, 0, 1]):
        node = node_with('parts_probe', {**MEASURED_VALUES, 'body.boxes': boxes})
        try:
            robot = node.declare_robot(measured=True)
            assert robot.footprint.parts == pytest.approx(tuple(float(v) for v in boxes[:4]))
            assert len(robot.footprint.boxes()) == 1
        finally:
            node.destroy_node()
    node = node_with('no_parts_probe', MEASURED_VALUES)
    try:
        assert node.declare_robot(measured=True).footprint.parts == ()
    finally:
        node.destroy_node()
