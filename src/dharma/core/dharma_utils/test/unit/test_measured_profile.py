from __future__ import annotations

from dataclasses import replace

from dharma_utils.config import build
from dharma_utils.robot import MEASURED, RobotProfile, require_measured

BODY_AND_LIMITS = {
    'base_height', 'footprint.front', 'footprint.rear', 'footprint.half_width',
    'limits.max_vx', 'limits.max_vy', 'limits.max_wz', 'limits.max_accel', 'limits.max_decel',
    'limits.max_yaw_accel', 'limits.reaction_time',
}  # fmt: skip


def test_the_body_and_the_limits_must_be_measured():
    assert set(MEASURED) == BODY_AND_LIMITS


def test_a_profile_of_unknown_origin_is_all_placeholders():
    """Built without parameters (tests, tools): nothing counts as measured, so it fails closed."""
    robot = build(RobotProfile)
    assert robot.given is None
    assert require_measured(robot) == [f'robot.{n}' for n in MEASURED]


def test_the_fields_the_parameters_set_are_measured():
    robot = build(RobotProfile, {'footprint.front': 0.5}).with_given(
        ['footprint.front', 'base_height', 'limits.max_decel', 'name']
    )
    assert robot.given == frozenset(['footprint.front', 'base_height', 'limits.max_decel', 'name'])
    missing = require_measured(robot)
    assert 'robot.footprint.front' not in missing and 'robot.base_height' not in missing
    assert 'robot.footprint.rear' in missing and 'robot.limits.max_vx' in missing
    assert len(missing) == len(MEASURED) - 3


def test_a_value_equal_to_the_default_still_counts_as_set():
    robot = build(RobotProfile).with_given(MEASURED)
    assert require_measured(robot) == []


def test_placeholders_name_every_field_left_at_its_default():
    robot = build(RobotProfile).with_given(['kinematics'])
    assert 'kinematics' not in robot.placeholders()
    assert {'footprint.front', 'frames.map', 'driver.namespace'} <= set(robot.placeholders())


def test_marking_keeps_the_values_and_equality():
    robot = build(RobotProfile, {'limits.max_decel': 1.2})
    marked = robot.with_given(['limits.max_decel'])
    assert marked == robot and marked.limits.max_decel == 1.2
    assert robot.given is None  # the original is unchanged


def test_a_changed_copy_forgets_what_was_measured():
    marked = build(RobotProfile).with_given(MEASURED)
    assert replace(marked, name='other').given is None
