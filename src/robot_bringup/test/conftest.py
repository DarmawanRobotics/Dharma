"""Fixtures shared by the bringup tests."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from robot_bringup import bringup

TEST = Path(__file__).resolve().parent
# Every measured field set; the template's config/robot.yaml has none, so it does not launch.
MEASURED_ROBOT = TEST / 'measured_robot.yaml'
MEASURED_KEYS = ('base_height', 'footprint', 'limits')


@pytest.fixture
def template_robot(tmp_path) -> str:
    """Return the template's robot file with the measured fields of the test robot filled in."""
    data = bringup.load_params(str(TEST.parent / 'config' / 'robot.yaml'))
    measured = bringup.load_params(str(MEASURED_ROBOT))['/**']['ros__parameters']['robot']
    robot = data['/**']['ros__parameters']['robot']
    robot.update({key: measured[key] for key in MEASURED_KEYS})
    target = tmp_path / 'template_robot.yaml'
    target.write_text(yaml.safe_dump(data))
    return str(target)
