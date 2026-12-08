"""The example robot file leaves the measured fields unset and names each one to measure."""

from __future__ import annotations

from pathlib import Path
import re

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
ROBOT = ROOT / 'robots' / 'example' / 'robot.yaml'
pytestmark = pytest.mark.skipif(not ROBOT.is_file(), reason='no robots/example in this checkout')
MEASURED = (
    'base_height',
    'footprint.front',
    'footprint.rear',
    'footprint.half_width',
    'limits.max_vx',
    'limits.max_vy',
    'limits.max_wz',
    'limits.max_accel',
    'limits.max_decel',
    'limits.max_yaw_accel',
    'limits.reaction_time',
)
BRAKING = ('max_decel', 'max_yaw_accel', 'reaction_time')


def commented_lines(text: str) -> dict[str, str]:
    """Return each commented-out '# key: # note' line of the robot block by its key."""
    return {m.group(1): m.group(0) for m in re.finditer(r'(?m)^ +# +(\w+):.*$', text)}


def test_the_robot_file_sets_no_measured_field():
    robot = yaml.safe_load(ROBOT.read_text(encoding='utf-8'))['/**']['ros__parameters']['robot']
    for name in MEASURED:
        value = robot
        for key in name.split('.'):
            value = value.get(key, {}) if isinstance(value, dict) else {}
        assert value == {}, name


def test_every_measured_field_is_named_and_marked_in_the_robot_file():
    lines = commented_lines(ROBOT.read_text(encoding='utf-8'))
    for name in MEASURED:
        assert '# measured' in lines[name.split('.')[-1]], name


def test_the_braking_fields_point_to_the_brake_test():
    text = ROBOT.read_text(encoding='utf-8')
    lines = commented_lines(text)
    for name in BRAKING:
        assert 'brake test' in lines[name], name
    assert 'scripts/brake_test.py' in text


def test_the_robot_file_has_no_urdf_field():
    """The robot model is the robot's or vendor's job: dharma_bringup #15 dropped bringup.urdf."""
    assert 'urdf' not in ROBOT.read_text(encoding='utf-8').lower()
