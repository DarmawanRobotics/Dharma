"""World and scenario files: a path, or a name shipped in the package's config/ directory."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
import yaml

from dharma_sim.core.config import SimConfig
from dharma_utils.config import build
from dharma_utils.io import expand

PACKAGE = 'dharma_sim'
NODE = 'sim_robot_node'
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


def node_sections(data, prefix: str = '') -> dict:
    """Return a file's sections by the name rcl gives them (nested keys joined with '/')."""
    found = {}
    for key, value in data.items() if isinstance(data, dict) else ():
        name = f'{prefix.rstrip("/")}/{str(key).lstrip("/")}' if prefix else str(key)
        if isinstance(value, dict) and 'ros__parameters' in value:
            found[name] = value
        elif isinstance(value, dict):
            found.update(node_sections(value, name))
    return found


def matches(pattern: list[str], name: list[str]) -> bool:
    """Return whether the tokens of a section name match a node's ('*' one, '**' any number)."""
    if not pattern:
        return not name
    if pattern[0] == '**':
        return any(matches(pattern[1:], name[i:]) for i in range(len(name) + 1))
    return bool(name) and pattern[0] in ('*', name[0]) and matches(pattern[1:], name[1:])


def sim_config(files=(), namespace: str = '') -> SimConfig:
    """Return the simulator's configuration: config/sim.yaml, then the files the launch passes."""
    # the launch's robot_params (or config/robot.yaml) and params_file, in its order: a product
    # that renames an output there renames it for the bringup too
    node = [t for t in f'{namespace.strip("/")}/{NODE}'.split('/') if t]
    shipped = os.path.join(get_package_share_directory(PACKAGE), 'config', SIM_FILE)
    values = {}
    for file in (shipped, *(os.path.expanduser(f.strip()) for f in files if f.strip())):
        with open(file, encoding='utf-8') as f:
            sections = node_sections(yaml.safe_load(f))
        for name, section in sections.items():
            if matches([t for t in name.split('/') if t], node):
                values.update(_dotted(section['ros__parameters'] or {}))
    return build(SimConfig, values)
