from __future__ import annotations

from launch.actions import GroupAction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node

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
