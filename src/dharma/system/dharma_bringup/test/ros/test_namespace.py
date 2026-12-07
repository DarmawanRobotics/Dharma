"""stack_ns: every package launch and the simulator run under one namespace, the driver not."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription
import pytest
from stub_product import PRODUCT_ROOT, STUB
from test_launch import merged_parameters, notes, robot, sim
import yaml

from dharma_bringup import stack

# The keys of dharma_rviz's layout that hold a topic name
TOPIC_KEYS = ('Topic', 'Update Topic', 'Description Topic')


def pushed(actions, key: str = 'ros_namespace', default='') -> dict:
    """Return package -> the launch configuration key in its include (default: its namespace)."""
    out = {}
    for group in (a for a in actions if isinstance(a, GroupAction)):
        ctx = LaunchContext()
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                out[Path(source.location).parent.parent.name] = ctx.launch_configurations.get(
                    key, default
                )
                break
            if any(w in type(sub).__name__ for w in ('Namespace', 'LaunchConfiguration', 'Remap')):
                sub.execute(ctx)
    return out


def test_every_include_of_the_simulator_runs_under_stack_ns(packages):
    namespaces = pushed(sim(stack_ns='fleet/r1'))
    assert set(namespaces) == {'dharma_sim', *(c[0] for c in stack.COMPONENTS.values())}
    assert set(namespaces.values()) == {'/fleet/r1'}, namespaces


def test_no_namespace_is_pushed_by_default(packages):
    assert set(pushed(robot()).values()) == {''}


def test_the_driver_keeps_its_own_namespace(packages):
    driver = packages / 'share' / 'my_driver' / 'launch' / 'bringup.launch.py'
    driver.parent.mkdir(parents=True, exist_ok=True)
    driver.write_text(STUB)
    namespaces = pushed(robot(robot_driver='my_driver', stack_ns='r1'))
    assert namespaces.pop('my_driver') == ''  # namespace:=<robot_ns> is its own argument
    assert set(namespaces.values()) == {'/r1'}


def test_health_expects_the_nodes_under_stack_ns(packages):
    data = merged_parameters(sim(stack_ns='fleet/r1'))
    expected = data[stack.HEALTH_NODE]['ros__parameters']['nodes']['expected']
    assert '/fleet/r1/health_monitor_node' in expected
    assert '/fleet/r1/sim_robot_node' in expected
    assert not [n for n in expected if n and not n.startswith('/fleet/r1/')], expected


def test_the_start_line_names_the_stack_namespace(packages):
    assert 'stack /fleet/r1,' in notes(sim(stack_ns='fleet/r1'))[0]
    assert 'stack /,' in notes(robot())[0]


def test_robot_takes_stack_ns_from_the_environment_and_sim_does_not(packages, monkeypatch):
    monkeypatch.setenv('STACK_NS', 'fleet/r2')
    assert 'stack /fleet/r2,' in notes(robot())[0]
    assert 'stack /,' in notes(sim())[0]  # the simulator ignores the environment
    assert 'stack /r1,' in notes(robot(stack_ns='r1'))[0]


def relative_outputs(tmp_path) -> str:
    """Return the stub robot file with no IMU and FAST-LIO on the simulator's relative names."""
    data = yaml.safe_load((PRODUCT_ROOT / 'config' / 'robot.yaml').read_text())
    robot = data['/**']['ros__parameters']['robot']
    robot['odometry']['topic'], robot['odometry']['cloud_topic'] = '', ''
    robot['odometry']['imu'] = ''
    robot['sensors']['imus'] = []
    del robot['sensors']['imu']
    path = tmp_path / 'relative_outputs.yaml'
    path.write_text(yaml.safe_dump(data))
    return str(path)


def test_only_the_simulator_runs_with_remaps_under_stack_ns(packages, tmp_path):
    actions = sim(stack_ns='fleet/r1', robot_params=relative_outputs(tmp_path))
    remaps = pushed(actions, 'ros_remaps', [])
    rules = dict(remaps.pop('dharma_sim'))
    assert rules['Odometry'] == '/Odometry'
    assert rules['cloud_registered_body'] == '/cloud_registered_body'
    assert rules['livox/imu'] == '/livox/imu'  # dharma_sim's IMU when none is described
    assert not any(remaps.values()), remaps
    assert not any(pushed(sim(), 'ros_remaps', []).values())


def test_absolute_names_of_the_robot_file_are_not_remapped(packages):
    rules = dict(pushed(sim(stack_ns='r1'), 'ros_remaps', [])['dharma_sim'])
    assert '/Odometry' not in rules and 'Odometry' not in rules  # the stub's: /Odometry
    assert '/livox/imu' not in rules and 'livox/imu' not in rules  # the stub's: /livox/imu


def test_rviz_reads_the_stack_under_stack_ns_and_the_robot_at_its_own_names(packages):
    rules = dict(pushed(sim(stack_ns='r1'), 'ros_remaps', [])['dharma_sim'])
    assert {t: rules.get(t) for t in stack.RVIZ_ROBOT_TOPICS} == {
        t: f'/{t}' for t in stack.RVIZ_ROBOT_TOPICS
    }
    assert 'map' not in rules and '/map' not in rules  # relative in the layout: under /r1


def layout_topics(node) -> set[str]:
    """Return every topic name a dharma_rviz layout (parsed YAML) names."""
    if isinstance(node, list):
        return {t for item in node for t in layout_topics(item)}
    if not isinstance(node, dict):
        return set()
    found = {v['Value'] for k, v in node.items() if k in TOPIC_KEYS and isinstance(v, dict)}
    return {t for t in found if t} | {t for v in node.values() for t in layout_topics(v)}


def test_the_rviz_layout_is_relative_and_names_the_robot_topics():
    try:
        share = get_package_share_directory('dharma_rviz')
    except PackageNotFoundError:
        pytest.skip('dharma_rviz is not installed')
    topics = layout_topics(yaml.safe_load((Path(share) / 'rviz' / 'robot.rviz').read_text()))
    assert not [t for t in topics if t.startswith('/')], sorted(topics)
    assert set(stack.RVIZ_ROBOT_TOPICS) <= topics, sorted(topics)
