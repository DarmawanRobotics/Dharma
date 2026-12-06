"""The simulated robot's profile (config/robot.yaml): every measured field is set in the file."""

from __future__ import annotations

from dataclasses import fields
from pathlib import Path

import yaml

from dharma_utils.robot import Footprint, Limits

ROBOT_FILE = Path(__file__).resolve().parents[2] / 'config' / 'robot.yaml'


def test_the_simulated_robot_sets_every_measured_field():
    """S1: base_height, the footprint and the limits are written out, never left to a default."""
    robot = yaml.safe_load(ROBOT_FILE.read_text(encoding='utf-8'))['/**']['ros__parameters']
    robot = robot['robot']
    assert isinstance(robot['base_height'], float)
    assert set(robot['footprint']) >= {f.name for f in fields(Footprint)}
    assert set(robot['limits']) >= {f.name for f in fields(Limits)}
