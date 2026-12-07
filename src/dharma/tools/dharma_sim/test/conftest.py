"""Shared fixtures: the simulated robot and the simulator's defaults as their files give them."""

from __future__ import annotations

from config_files import robot_params, sim_params
import pytest

from dharma_sim.core.config import SimConfig
from dharma_utils.config import build
from dharma_utils.robot import RobotProfile


@pytest.fixture
def robot() -> RobotProfile:
    """Return the profile of config/robot.yaml, every measured field set explicitly."""
    return build(RobotProfile, robot_params(), 'robot.')


@pytest.fixture
def sim_config() -> SimConfig:
    """Return the configuration of config/sim.yaml, as the launch gives it to the node."""
    return build(SimConfig, sim_params())
