"""health.launch.py: parameter order, empty arguments never override, missing files fail."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch_ros.actions import Node
import pytest
import rclpy
import yaml

from dharma_health.core.config import HealthConfig
from dharma_utils.config import build, entries
from dharma_utils.ros import compat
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
    assert params[1:3] == [str(robot), str(extra)] and params[-1] == {'use_sim_time': True}
    named = yaml.safe_load(Path(params[3]).read_text())  # Foxy: node-name entries win over /**
    assert named == {'health_monitor_node': {'ros__parameters': {'use_sim_time': True}}}


def effective(parameters: list, node: str, names: tuple, tmp_path) -> dict:
    """Return the parameters rcl gives node for a launch `parameters` list (dicts as /**)."""
    args = ['--ros-args']
    for i, entry in enumerate(parameters):
        path = entry
        if isinstance(entry, dict):  # what launch_ros does with a dict
            path = tmp_path / f'dict_{i}.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': entry}}))
        args += ['--params-file', str(path)]
    compat.init()
    try:
        probe = rclpy.create_node(
            node, cli_args=args, automatically_declare_parameters_from_overrides=True
        )
        values = {name: probe.get_parameter(name).value for name in names}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def test_set_arguments_win_over_node_entries_of_params_files(launch_module, tmp_path):
    """Foxy: use_sim_time:=true beats `health_monitor_node: use_sim_time: false` of a file."""
    extra = tmp_path / 'extra.yaml'
    extra.write_text('health_monitor_node:\n  ros__parameters:\n    use_sim_time: false\n')
    params = launch_module.parameters(context(params_file=str(extra), use_sim_time='true'))
    assert effective(params, 'health_monitor_node', ('use_sim_time',), tmp_path) == {
        'use_sim_time': True
    }


def test_missing_file_fails(launch_module, tmp_path):
    with pytest.raises(FileNotFoundError, match=r'typo\.yaml does not exist'):
        launch_module.parameters(context(params_file=str(tmp_path / 'typo.yaml')))


def test_home_in_file_argument(launch_module, tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    (tmp_path / 'robot.yaml').write_text('{}')
    params = launch_module.parameters(context(robot_params='~/robot.yaml'))
    assert params[1] == str(tmp_path / 'robot.yaml')


@pytest.mark.parametrize(('word', 'value'), [('on', True), ('1', True), ('OFF', False)])
def test_sim_time_words_of_dharma_utils(launch_module, word, value):
    assert launch_module.parameters(context(use_sim_time=word))[-1] == {'use_sim_time': value}


def test_sim_time_that_is_no_boolean_fails(launch_module):
    with pytest.raises(ValueError, match='use_sim_time'):
        launch_module.parameters(context(use_sim_time='maybe'))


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


def test_default_config_watches_nothing():
    """The stack's file names no sensor: the bringup derives topics and rules from the robot."""
    data = yaml.safe_load((ROOT / 'config' / 'health_params.yaml').read_text())
    (section,) = data.values()
    config = build(HealthConfig, dict(flatten('', section['ros__parameters'])))
    assert not [t for t in config.sensors.topics if t.strip()]
    assert all(not r.startswith('sensor:') for r in config.degradation.rules)
