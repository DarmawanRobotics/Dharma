from __future__ import annotations

from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
from dharma_utils.ros import launch as dl


def _texts(action) -> list:
    """Return the literal parts of a process command line."""
    return [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]


def test_node_with_ros_arguments_and_respawn():
    node = dl.node(
        package='demo_nodes_py',
        executable='talker',
        name='talker',
        respawn=True,
        respawn_delay=2,
        ros_arguments=['--log-level', 'debug'],
        arguments=['extra'],
        output='screen',
    )
    assert isinstance(node, Node)
    texts = _texts(node)
    assert 'extra' in texts and '--log-level' in texts and 'debug' in texts
    if dl.RESPAWN:
        assert getattr(node, '_ExecuteLocal__respawn', True) is True


def test_node_without_options_and_substituted_respawn():
    plain = dl.node(package='demo_nodes_py', executable='talker')
    assert '--log-level' not in _texts(plain)
    assert isinstance(dl.node(package='p', executable='e', respawn=LaunchConfiguration('r')), Node)


def test_feature_flags_match_the_installed_launch():
    assert dl._accepts(Node, 'respawn') == dl.RESPAWN
    assert dl._accepts(Node, 'ros_arguments') == dl.ROS_ARGUMENTS
    assert dl._accepts(GroupAction, 'forwarding') == dl.FORWARDING
    assert dl._accepts(Node, 'package') and not dl._accepts(Node, 'no_such_argument')


def test_group_without_forwarding():
    group = dl.group([dl.node(package='p', executable='e')], forwarding=False)
    assert isinstance(group, GroupAction)


def _effective(parameters: list, name: str, names: tuple, namespace=None) -> dict:
    """Return the values rcl gives the node for a launch ``parameters`` list (real launch_ros)."""
    action = Node(
        package='p', executable='e', name=name, namespace=namespace, parameters=parameters
    )
    action._perform_substitutions(LaunchContext())  # writes the dicts as launch_ros does
    texts = _texts(action)
    files = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            name,
            namespace=namespace or '',
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        values = {n: probe.get_parameter(n).value for n in names if probe.has_parameter(n)}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def _defaults(tmp_path: Path, node: str) -> str:
    path = tmp_path / 'defaults.yaml'
    section = {'mode': 'default', 'rate': 1.0, 'kept': 'd', 'names': ['x']}
    path.write_text(yaml.safe_dump({node: {'ros__parameters': section}}))
    return str(path)


def test_node_overrides_win_over_the_defaults_file(tmp_path):
    """Foxy applies the node's section over /** entries: the overrides are written there too."""
    defaults = _defaults(tmp_path, 'overrides_probe')
    extra = dl.node_overrides('overrides_probe', {'mode': 'set', 'rate': 5.0, 'names': ('a', 'b')})
    names = ('mode', 'rate', 'kept', 'names')
    values = _effective([defaults, *extra], 'overrides_probe', names)
    assert values == {'mode': 'set', 'rate': 5.0, 'kept': 'd', 'names': ['a', 'b']}


def test_node_overrides_reach_a_namespaced_node(tmp_path):
    """In a namespace the node's section does not match; the dict entry still applies."""
    defaults = _defaults(tmp_path, 'overrides_ns_probe')
    extra = dl.node_overrides('overrides_ns_probe', {'mode': 'set'})
    values = _effective([defaults, *extra], 'overrides_ns_probe', ('mode',), namespace='ns_probe')
    assert values == {'mode': 'set'}


def test_node_overrides_without_values_and_file_contents():
    assert dl.node_overrides('n', {}) == []
    path, values = dl.node_overrides('n', {'list': (1, 2), 'nested': {'a': (0.5,)}})
    assert values == {'list': [1, 2], 'nested': {'a': [0.5]}}
    assert yaml.safe_load(Path(path).read_text()) == {'n': {'ros__parameters': values}}
    Path(path).unlink()


@pytest.mark.parametrize('word', ['true', 'True', ' TRUE ', '1', 'yes', 'Yes', 'on', 'ON', True])
def test_boolean_reads_every_true_word(word):
    assert dl.boolean(word) is True


@pytest.mark.parametrize('word', ['false', 'False', '0', 'no', 'off', ' OFF ', '', '  ', False])
def test_boolean_reads_every_false_word_and_an_empty_argument(word):
    assert dl.boolean(word) is False


def test_boolean_rejects_a_word_that_is_neither():
    with pytest.raises(ValueError, match="rviz: 'ture' is not a boolean"):
        dl.boolean('ture', 'rviz')


def test_sim_time_is_set_by_a_non_empty_argument_only():
    assert dl.sim_time('') == {}
    assert dl.sim_time('  ') == {}
    for word in ('true', '1', 'yes', 'on', 'TRUE', ' On '):
        assert dl.sim_time(word) == {'use_sim_time': True}, word
    for word in ('false', '0', 'no', 'off', 'False'):
        assert dl.sim_time(word) == {'use_sim_time': False}, word
    with pytest.raises(ValueError, match="use_sim_time: 'sim' is not a boolean"):
        dl.sim_time('sim')


def test_parameter_files_skip_empty_and_repeated_arguments(tmp_path, monkeypatch):
    defaults = _defaults(tmp_path, 'n')
    robot = tmp_path / 'robot.yaml'
    robot.write_text('{}')
    files = dl.parameter_files(defaults, ['', f' {robot} ', defaults, str(robot), '  '])
    assert files == [defaults, str(robot)]
    assert dl.parameter_files(defaults) == [defaults]
    monkeypatch.setenv('HOME', str(tmp_path))
    assert dl.parameter_files(defaults, ['~/robot.yaml']) == [defaults, str(robot)]


def test_parameter_files_fail_on_a_set_file_that_is_missing(tmp_path):
    missing = tmp_path / 'missing.yaml'
    with pytest.raises(FileNotFoundError, match=r'missing\.yaml does not exist'):
        dl.parameter_files(_defaults(tmp_path, 'n'), [str(missing)])


def test_parameters_are_defaults_then_files_then_launch_arguments(tmp_path):
    """use_sim_time:=1 reaches the node as True, and an empty argument overrides nothing."""
    name = 'parameters_probe'
    defaults = _defaults(tmp_path, name)
    site = tmp_path / 'site.yaml'
    site.write_text(yaml.safe_dump({name: {'ros__parameters': {'rate': 2.0, 'mode': 'site'}}}))
    extra = {'mode': ' set ', 'kept': '', 'names': None}
    params = dl.parameters(name, defaults, ['', str(site)], extra, use_sim_time='1')
    assert params[:2] == [defaults, str(site)]
    names = ('mode', 'rate', 'kept', 'names', 'use_sim_time')
    assert _effective(params, name, names) == {
        'mode': 'set', 'rate': 2.0, 'kept': 'd', 'names': ['x'], 'use_sim_time': True,
    }  # fmt: skip


def test_parameters_leave_sim_time_to_the_files_when_the_argument_is_empty(tmp_path):
    name = 'sim_time_probe'
    defaults = tmp_path / 'sim.yaml'
    defaults.write_text(yaml.safe_dump({name: {'ros__parameters': {'use_sim_time': True}}}))
    assert dl.parameters(name, str(defaults)) == [str(defaults)]
    off = dl.parameters(name, str(defaults), use_sim_time='off')
    assert _effective([str(defaults)], name, ('use_sim_time',)) == {'use_sim_time': True}
    assert _effective(off, name, ('use_sim_time',)) == {'use_sim_time': False}
