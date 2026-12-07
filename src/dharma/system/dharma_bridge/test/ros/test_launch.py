"""bridge.launch.py: parameter order, empty arguments never override, missing files fail."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch_ros.actions import Node, PushRosNamespace
import pytest
import rclpy
import yaml

from dharma_bridge.core.config import BridgeConfig
from dharma_utils.config import build, entries
from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl

ROOT = Path(__file__).resolve().parents[2]
DEFAULTS = {'params_file': '', 'robot_params': '', 'use_sim_time': '', 'log_level': 'info'}


@pytest.fixture
def launch_module(monkeypatch):
    """The launch file as a module, reading config/ from the source tree."""
    spec = importlib.util.spec_from_file_location(
        'bridge_launch', ROOT / 'launch/bridge.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'config_file', lambda name: str(ROOT / 'config' / name))
    return module


def context(namespace: str = '', **values) -> LaunchContext:
    ctx = LaunchContext()
    ctx.launch_configurations.update({**DEFAULTS, **values})
    if namespace:
        PushRosNamespace(namespace).execute(ctx)  # as a group around the include does
    return ctx


def test_defaults_only(launch_module, monkeypatch):
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', True)  # Foxy gets a copy (tests below)
    params = launch_module.parameters(context())
    assert params == [str(ROOT / 'config' / 'bridge_params.yaml')]
    actions = launch_module.launch_setup(context())
    assert len(actions) == 1 and isinstance(actions[0], Node)


def test_order_and_sim_time(launch_module, tmp_path):
    robot, extra = tmp_path / 'robot.yaml', tmp_path / 'extra.yaml'
    robot.write_text('{}')
    extra.write_text('{}')
    ctx = context(robot_params=str(robot), params_file=str(extra), use_sim_time='true')
    params = launch_module.parameters(ctx)
    assert params[1:3] == [str(robot), str(extra)] and params[-1] == {'use_sim_time': True}
    named = yaml.safe_load(Path(params[3]).read_text())  # the full name beats every section
    assert named == {'/bridge_node': {'ros__parameters': {'use_sim_time': True}}}


def effective(parameters: list, node: str, names: tuple, tmp_path, namespace: str = '') -> dict:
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
            node,
            namespace=namespace or None,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        values = {name: probe.get_parameter(name).value for name in names}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def test_set_arguments_win_over_node_entries_of_params_files(launch_module, tmp_path):
    """Foxy: use_sim_time:=true beats `bridge_node: use_sim_time: false` of a file."""
    extra = tmp_path / 'extra.yaml'
    extra.write_text('bridge_node:\n  ros__parameters:\n    use_sim_time: false\n')
    params = launch_module.parameters(context(params_file=str(extra), use_sim_time='true'))
    assert effective(params, 'bridge_node', ('use_sim_time',), tmp_path) == {'use_sim_time': True}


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
    """Every key of config/bridge_params.yaml is a parameter and its value is valid."""
    data = yaml.safe_load((ROOT / 'config' / 'bridge_params.yaml').read_text())
    values = dict(flatten('', data['/**/bridge_node']['ros__parameters']))
    unknown = set(values) - {e.name for e in entries(BridgeConfig)}
    assert not unknown
    build(BridgeConfig, values)


def test_default_config_restates_no_default():
    """config/bridge_params.yaml holds only the values that differ from the dataclasses."""
    data = yaml.safe_load((ROOT / 'config' / 'bridge_params.yaml').read_text())
    values = dict(flatten('', data['/**/bridge_node']['ros__parameters']))
    defaults = {e.name: e.default for e in entries(BridgeConfig)}
    assert [name for name, value in values.items() if value == defaults[name]] == []


def test_the_node_section_of_the_defaults_matches_any_namespace():
    """The defaults key the node '/**/bridge_node', after an empty '/**' that comes first."""
    data = yaml.safe_load((ROOT / 'config' / 'bridge_params.yaml').read_text())
    # '/**' first: rcl applies the sections in the order their names first appear
    assert list(data) == ['/**', '/**/bridge_node']
    assert data['/**'] == {'ros__parameters': {}}


@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_a_namespaced_node_reads_the_defaults(launch_module, tmp_path, monkeypatch, foxy):
    """Under PushRosNamespace('robot1') the node gets every value of its section."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    data = yaml.safe_load((ROOT / 'config' / 'bridge_params.yaml').read_text())
    expected = dict(flatten('', data['/**/bridge_node']['ros__parameters']))
    assert expected
    expected['use_sim_time'] = True  # the launch arguments win in a namespace too
    params = launch_module.parameters(context('robot1', use_sim_time='true'))
    values = effective(params, 'bridge_node', tuple(expected), tmp_path, '/robot1')
    assert values == expected


@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_an_override_under_the_full_name_wins_in_a_namespace(
    launch_module, tmp_path, monkeypatch, foxy
):
    """A params_file value under /robot1/bridge_node beats the '/**/bridge_node' default."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    extra = tmp_path / 'extra.yaml'
    section = {'ros__parameters': {'link': {'key_file': '/k'}}}
    extra.write_text(yaml.safe_dump({'/robot1/bridge_node': section}))
    params = launch_module.parameters(context('robot1', params_file=str(extra)))
    names = ('link.key_file', 'link.password_file')
    values = effective(params, 'bridge_node', names, tmp_path, '/robot1')
    assert values == {'link.key_file': '/k', 'link.password_file': '~/.dharma/bridge/password'}


def test_on_foxy_a_file_naming_a_namespaced_node_twice_stops_the_launch(
    launch_module, tmp_path, monkeypatch
):
    """Foxy copies: '/**/bridge_node' and '/robot1/bridge_node' in one file are refused."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    extra = tmp_path / 'extra.yaml'
    section = {'ros__parameters': {'link': {'key_file': '/k'}}}
    extra.write_text(yaml.safe_dump({'/**/bridge_node': section, '/robot1/bridge_node': section}))
    with pytest.raises(ValueError, match='both name /robot1/bridge_node'):
        launch_module.parameters(context('robot1', params_file=str(extra)))
