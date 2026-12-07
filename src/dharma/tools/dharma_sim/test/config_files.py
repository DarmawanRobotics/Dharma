"""The simulator's own files, as the launch passes them: config/sim.yaml and config/robot.yaml."""

from __future__ import annotations

from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
ROBOT_FILE = CONFIG / 'robot.yaml'
SIM_FILE = CONFIG / 'sim.yaml'


def dotted(values: dict, prefix: str = '') -> dict:
    """Return nested parameters as dotted names (robot.footprint.front: 0.4)."""
    out = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        out.update(dotted(value, f'{name}.') if isinstance(value, dict) else {name: value})
    return out


def parameters(file: Path, section: str) -> dict:
    """Return the ros__parameters of one section of a parameter file, as dotted names."""
    data = yaml.safe_load(file.read_text(encoding='utf-8'))
    return dotted(data[section]['ros__parameters'])


def robot_params() -> dict:
    """Return the simulated robot's profile (robot.*), every measured field set."""
    return parameters(ROBOT_FILE, '/**')


def sim_params() -> dict:
    """Return sim_robot_node's defaults: the simulated sensor's names among them."""
    return parameters(SIM_FILE, '/**/sim_robot_node')
