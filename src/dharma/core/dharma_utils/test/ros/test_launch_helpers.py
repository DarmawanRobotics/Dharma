from __future__ import annotations

from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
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
