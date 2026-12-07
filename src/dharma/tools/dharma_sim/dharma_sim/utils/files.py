"""World and scenario files: a path, or a name shipped in the package's config/ directory."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
import yaml

from dharma_sim.core.config import SimConfig
from dharma_utils.config import build
from dharma_utils.io import expand

PACKAGE = 'dharma_sim'
DEFAULT_WORLD = 'mall_loop'
ROBOT_FILE = 'robot.yaml'  # config/robot.yaml: the simulated robot's profile
SIM_FILE = 'sim.yaml'  # config/sim.yaml: sim_robot_node's defaults, the sensor's names among them
STACK_FILE = 'stack.yaml'  # config/stack.yaml: the stack's parameters for the simulated robot
SITES_DIR = '/tmp/dharma_sim/sites'
"""Scratch sites directory of the simulator, apart from the robot's (which remembers its site)."""


def resolve(value: str, kind: str) -> str:
    """Return the file of a world or scenario: a path, or a name in config/<kind>/<name>.yaml."""
    value = value.strip()
    if os.sep in value or value.endswith(('.yaml', '.yml')):
        return expand(value)
    share = get_package_share_directory(PACKAGE)
    return os.path.join(share, 'config', kind, f'{value}.yaml')


def world_file(value: str) -> str:
    """Return the world file ('' : the default world)."""
    return resolve(value or DEFAULT_WORLD, 'worlds')


def scenario_file(value: str) -> str:
    """Return the scenario file, '' when there is none."""
    return resolve(value, 'scenarios') if value.strip() else ''


def _dotted(values: dict, prefix: str = '') -> dict:
    """Return nested parameters as dotted names (lidar.frame: livox_frame)."""
    out = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        out.update(_dotted(value, f'{name}.') if isinstance(value, dict) else {name: value})
    return out


def sim_config() -> SimConfig:
    """Return the simulator's configuration as its shipped config/sim.yaml sets it."""
    path = os.path.join(get_package_share_directory(PACKAGE), 'config', SIM_FILE)
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return build(SimConfig, _dotted(data['/**/sim_robot_node']['ros__parameters']))
