"""health.launch.py: parameter order, empty arguments never override, missing files fail."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch_ros.actions import Node
import pytest
import yaml

from dharma_health.core.config import HealthConfig
from dharma_utils.config import build, entries
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[2]
DEFAULTS = {'params_file': '', 'robot_params': '', 'use_sim_time': '', 'log_level': 'info'}


@pytest.fixture
def launch_module(monkeypatch):
    """The launch file as a module, reading config/ from the source tree."""
    spec = importlib.util.spec_from_file_location(
        'health_launch', ROOT / 'launch/health.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'config_file', lambda name: str(ROOT / 'config' / name))
    return module


def context(**values) -> LaunchContext:
    ctx = LaunchContext()
    ctx.launch_configurations.update({**DEFAULTS, **values})
    return ctx


def test_defaults_only(launch_module):
    params = launch_module.parameters(context())
    assert params == [str(ROOT / 'config' / 'health_params.yaml')]
    actions = launch_module.launch_setup(context())
    assert len(actions) == 1 and isinstance(actions[0], Node)


def test_order_and_sim_time(launch_module, tmp_path):
    robot, extra = tmp_path / 'robot.yaml', tmp_path / 'extra.yaml'
    robot.write_text('{}')
    extra.write_text('{}')
    ctx = context(robot_params=str(robot), params_file=str(extra), use_sim_time='true')
    params = launch_module.parameters(ctx)
    assert params[1:] == [str(robot), str(extra), {'use_sim_time': True}]


def test_missing_file_fails(launch_module, tmp_path):
    with pytest.raises(FileNotFoundError, match='params_file'):
        launch_module.parameters(context(params_file=str(tmp_path / 'typo.yaml')))


def flatten(prefix: str, value):
    if isinstance(value, dict):
        for k, v in value.items():
            yield from flatten(f'{prefix}{k}.', v)
    else:
        yield prefix[:-1], value


def test_default_config_is_valid():
    """Every key of config/health_params.yaml is a parameter and its value is valid."""
    data = yaml.safe_load((ROOT / 'config' / 'health_params.yaml').read_text())
    values = dict(flatten('', data['health_monitor_node']['ros__parameters']))
    unknown = set(values) - {e.name for e in entries(HealthConfig)}
    assert not unknown
    build(HealthConfig, values)
