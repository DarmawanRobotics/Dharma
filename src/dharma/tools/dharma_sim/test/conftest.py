"""Shared fixtures: the simulated robot as its profile file describes it."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from dharma_utils.config import build
from dharma_utils.robot import RobotProfile

ROBOT_FILE = Path(__file__).resolve().parents[1] / 'config' / 'robot.yaml'


def dotted(values: dict, prefix: str = '') -> dict:
    """Return nested parameters as dotted names (robot.footprint.front: 0.4)."""
    out = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        out.update(dotted(value, f'{name}.') if isinstance(value, dict) else {name: value})
    return out


@pytest.fixture
def robot() -> RobotProfile:
    """Return the profile of config/robot.yaml, every measured field set explicitly."""
    params = yaml.safe_load(ROBOT_FILE.read_text(encoding='utf-8'))['/**']['ros__parameters']
    return build(RobotProfile, dotted(params), 'robot.')
