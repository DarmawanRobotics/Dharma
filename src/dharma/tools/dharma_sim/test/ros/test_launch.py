"""Launch file: parameter order, empty arguments never override, site drawing."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch.launch_context import LaunchContext
import pytest
import rclpy
import yaml

from dharma_sim.utils import files
from dharma_utils.io import SiteLayout, read_route, read_site_tags
from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl

ROOT = Path(__file__).resolve().parents[2]
DEFAULTS = Path(get_package_share_directory('dharma_sim')) / 'config' / 'sim.yaml'
ROBOT = Path(get_package_share_directory('dharma_sim')) / 'config' / 'robot.yaml'


def load_launch():
    """Import launch/sim.launch.py as a module."""
    spec = importlib.util.spec_from_file_location('sim_launch', ROOT / 'launch' / 'sim.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def configured(monkeypatch, **values):
    """Return (parameters of sim_robot_node, actions) of the launch file for these arguments."""
    launch, nodes = load_launch(), []
    monkeypatch.setattr(launch.dl, 'node', lambda **kwargs: nodes.append(kwargs) or kwargs)
    context = LaunchContext()
    for argument in launch.generate_launch_description().get_launch_arguments():
        default = ''.join(s.perform(context) for s in argument.default_value)
        context.launch_configurations[argument.name] = values.get(argument.name, default)
    if 'ros_namespace' in values:  # what PushRosNamespace sets
        context.launch_configurations['ros_namespace'] = values['ros_namespace']
    actions = launch.launch_setup(context)
    return nodes[0]['parameters'], actions


def files_as_given(monkeypatch):
    """Make the launch pass the files themselves (Foxy's per-node copies: the H10 test)."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', True)


def test_parameter_files_in_order_and_empty_arguments_never_override(monkeypatch, tmp_path):
    """Defaults first, then the robot profile and params_file; only set arguments override."""
    robot, extra = tmp_path / 'robot.yaml', tmp_path / 'extra.yaml'
    robot.write_text('{}')
    extra.write_text('{}')
    files_as_given(monkeypatch)
    params, _ = configured(monkeypatch)
    assert params == [str(DEFAULTS), str(ROBOT)]  # S1: no robot_params, the simulated robot
    params, _ = configured(monkeypatch, robot_params=str(robot), params_file=str(extra))
    assert params == [str(DEFAULTS), str(robot), str(extra)]
    params, _ = configured(monkeypatch, world='w', robot_ns=' ')
    assert params[-1] == {'world_file': 'w'}


def test_use_sim_time_takes_every_boolean_word(monkeypatch):
    """T6: use_sim_time:=on means true here as in every package (it was false here)."""
    for word, value in (('on', True), ('1', True), ('yes', True), ('False', False)):
        params, _ = configured(monkeypatch, use_sim_time=word)
        assert params[-1] == {'use_sim_time': value}, word
    files_as_given(monkeypatch)
    params, _ = configured(monkeypatch)
    assert params == [str(DEFAULTS), str(ROBOT)]  # empty: the parameter files decide


def test_a_word_that_is_not_a_boolean_stops_the_launch(monkeypatch):
    """use_sim_time:=maybe and rviz:=maybe raise instead of meaning false."""
    with pytest.raises(ValueError, match='use_sim_time'):
        configured(monkeypatch, use_sim_time='maybe')
    with pytest.raises(ValueError, match='rviz'):
        configured(monkeypatch, rviz='maybe')


def test_rviz_takes_every_boolean_word(monkeypatch):
    """rviz:=yes starts RViz like rviz:=true."""
    assert len(configured(monkeypatch, rviz='yes')[1]) == 2
    assert len(configured(monkeypatch, rviz='off')[1]) == 1


def test_a_missing_parameter_file_stops_the_launch(monkeypatch, tmp_path):
    """A set params_file or robot_params that does not exist raises instead of being skipped."""
    with pytest.raises(FileNotFoundError):
        configured(monkeypatch, params_file=str(tmp_path / 'missing.yaml'))
    with pytest.raises(FileNotFoundError):
        configured(monkeypatch, robot_params=str(tmp_path / 'missing.yaml'))


def ros_args(parameters: list, tmp_path) -> list[str]:
    """Return the command line a launch `parameters` list gives a node (dicts as /**)."""
    args = ['--ros-args']
    for i, entry in enumerate(parameters):
        path = entry
        if isinstance(entry, dict):  # what launch_ros does with a dict
            path = tmp_path / f'dict_{i}.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': entry}}))
        args += ['--params-file', str(path)]
    return args


def effective(parameters: list, node: str, names: tuple, tmp_path) -> dict:
    """Return the parameters rcl gives node for a launch `parameters` list (dicts as /**)."""
    args = ros_args(parameters, tmp_path)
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


def test_set_arguments_win_over_the_defaults_file(monkeypatch, tmp_path):
    """Foxy: a launch argument beats the node's entry of config/sim.yaml (rcl precedence)."""
    params, _ = configured(monkeypatch, scenario='drift', robot_ns='r2', world='')
    names = ('scenario_file', 'robot_ns', 'world_file')
    values = effective(params, 'sim_robot_node', names, tmp_path)
    assert values['scenario_file'] == 'drift' and values['robot_ns'] == 'r2'
    assert values['world_file'] == ''  # empty arguments never override


def test_arguments_of_the_launch_contract():
    """params_file, robot_params, use_sim_time and log_level, like every Dharma package."""
    names = {a.name for a in load_launch().generate_launch_description().get_launch_arguments()}
    assert {'params_file', 'robot_params', 'use_sim_time', 'log_level'} <= names
    assert {'world', 'scenario', 'site', 'sites_dir'} <= names


def test_no_driver_namespace_of_its_own(monkeypatch, tmp_path):
    """T7: by default the driver topics are relative, and RViz's remaps follow robot_ns."""
    params, _ = configured(monkeypatch)
    assert effective(params, 'sim_robot_node', ('robot_ns',), tmp_path) == {'robot_ns': ''}
    launch = load_launch()
    assert launch.driver_remaps('') == []
    assert launch.driver_remaps('/r2/') == [('battery', '/r2/battery'), ('cmd_vel', '/r2/cmd_vel')]


def test_sites_dir_default_is_the_package_constant():
    """T7: the scratch sites directory is named once, in dharma_sim.utils.files."""
    arguments = load_launch().generate_launch_description().get_launch_arguments()
    default = {a.name: a.default_value for a in arguments}['sites_dir']
    assert ''.join(s.perform(LaunchContext()) for s in default) == files.SITES_DIR


def test_draw_site_writes_map_tags_and_route(tmp_path):
    """site:= writes the world's map, its tags and its route (no POIs or tours)."""
    launch = load_launch()
    world = str(ROOT / 'config' / 'worlds' / 'mall_loop.yaml')
    assert launch.draw_site(world, str(tmp_path), 'mall')
    layout = SiteLayout(str(tmp_path), 'mall')
    assert Path(layout.map_yaml).is_file()
    assert read_site_tags(layout.tags)[0]['base_map'].pose
    assert len(read_route(str(Path(layout.routes) / 'mall_loop.csv'))) > 100
    assert not launch.draw_site(world, str(tmp_path), 'mall')  # left alone the second time


def test_robot_ns_wins_over_the_described_driver_namespace(monkeypatch, tmp_path):
    """The hub passes robot_params (robot.driver.*) and robot_ns:=r2: the sim drives on /r2."""
    from dharma_sim.sim_robot_node import SimRobotNode  # here: rclpy node, only this test

    robot = tmp_path / 'robot.yaml'
    driver = {'namespace': 'robot', 'cmd_vel_topic': 'cmd_vel', 'cmd_vel_type': 'twist'}
    robot.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'robot': {'driver': driver}}}}))
    params, _ = configured(monkeypatch, robot_params=str(robot), robot_ns='r2')
    compat.init()
    try:
        node = SimRobotNode(cli_args=ros_args(params, tmp_path))
        try:
            assert node.count_subscribers('/r2/cmd_vel') == 1
            assert node.count_subscribers('/robot/cmd_vel') == 0
            assert node.count_publishers('/r2/battery') == 1
        finally:
            node.destroy_node()
    finally:
        compat.try_shutdown()


@pytest.mark.parametrize('rewrite', [False, True])
@pytest.mark.parametrize('namespace', ['', 'r1'])
def test_a_node_under_a_namespace_reads_the_defaults_file(
    monkeypatch, tmp_path, rewrite, namespace
):
    """H10: sim_robot_node reads config/sim.yaml under any namespace, also on Foxy (rewrite)."""
    if not rewrite and not dl.WILDCARD_SECTIONS:
        pytest.skip("Foxy's rcl reads no '/**/<node>' section: the launch always rewrites")
    # rewrite: Foxy's way, the node gets its own copy of the file with the section under '/**'
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', not rewrite)
    params, _ = configured(monkeypatch, scenario='drift', ros_namespace=namespace)
    sections = list(yaml.safe_load(Path(params[0]).read_text()))
    assert sections == ['/**' if rewrite else '/**/sim_robot_node']
    compat.init()
    try:
        probe = rclpy.create_node(
            'sim_robot_node',
            namespace=namespace,
            cli_args=ros_args(params, tmp_path),
            automatically_declare_parameters_from_overrides=True,
        )
        try:
            assert probe.has_parameter('initial_pose_hz')  # only in config/sim.yaml
            assert probe.get_parameter('scenario_file').value == 'drift'
        finally:
            probe.destroy_node()
    finally:
        compat.try_shutdown()


def test_the_foxy_copies_check_the_files_against_the_full_name(monkeypatch, tmp_path):
    """Foxy: a params_file naming the pushed node both ways is refused (namespace= is passed)."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    extra = tmp_path / 'extra.yaml'
    both = {'ros__parameters': {'seed': 7}}
    extra.write_text(yaml.safe_dump({'/**/sim_robot_node': both, '/r1/sim_robot_node': both}))
    with pytest.raises(ValueError, match='/r1/sim_robot_node'):
        configured(monkeypatch, params_file=str(extra), ros_namespace='r1')


@pytest.mark.parametrize('rewrite', [False, True])
@pytest.mark.parametrize(
    ('section', 'seed', 'max_vx'),
    [
        ('/**', 7, 0.3),  # laid over the robot profile's '/**': wins for every key
        ('/r1/sim_robot_node', 7, 0.3),  # a name first seen after '/**' is applied after it
        ('/**/sim_robot_node', 7, None),  # applied first (config/sim.yaml): refused
        ('sim_robot_node', 0, 0.8),  # the plain name is /sim_robot_node: not this node
    ],
)
def test_where_a_params_file_override_wins(monkeypatch, tmp_path, rewrite, section, seed, max_vx):
    """README: which params_file section beats config/robot.yaml (robot.limits.max_vx: 0.8)."""
    if not rewrite and not dl.WILDCARD_SECTIONS:
        pytest.skip("Foxy's rcl reads no '/**/<node>' section: the launch always rewrites")
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', not rewrite)
    extra = tmp_path / 'extra.yaml'
    values = {'seed': 7, 'robot': {'limits': {'max_vx': 0.3}}}
    extra.write_text(yaml.safe_dump({section: {'ros__parameters': values}}))
    if max_vx is None:  # the profile's '/**' would win: the launch names the key and stops
        with pytest.raises(ValueError, match=r'robot\.limits\.max_vx'):
            configured(monkeypatch, params_file=str(extra), ros_namespace='r1')
        return
    params, _ = configured(monkeypatch, params_file=str(extra), ros_namespace='r1')
    compat.init()
    try:
        probe = rclpy.create_node(
            'sim_robot_node',
            namespace='r1',
            cli_args=ros_args(params, tmp_path),
            automatically_declare_parameters_from_overrides=True,
        )
        try:
            assert probe.get_parameter('seed').value == seed
            assert probe.get_parameter('robot.limits.max_vx').value == max_vx
        finally:
            probe.destroy_node()
    finally:
        compat.try_shutdown()


@pytest.mark.parametrize('namespace', ['', 'r1'])
def test_a_node_section_override_the_profile_would_hide_stops_the_launch(
    monkeypatch, tmp_path, namespace
):
    """A '/**/sim_robot_node' key the robot profile sets under '/**' is refused, not ignored."""
    robot, extra = tmp_path / 'robot.yaml', tmp_path / 'extra.yaml'
    robot.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'robot': {'base_height': 0.4}}}}))
    own = {'seed': 7, 'robot': {'base_height': 0.5}}
    extra.write_text(yaml.safe_dump({'/**/sim_robot_node': {'ros__parameters': own}}))
    given = {'robot_params': str(robot), 'params_file': str(extra), 'ros_namespace': namespace}
    with pytest.raises(ValueError, match=r'robot\.base_height') as refused:
        configured(monkeypatch, **given)
    assert 'seed' not in str(refused.value)  # only the keys the profile would hide
    extra.write_text(yaml.safe_dump({'/**/sim_robot_node': {'ros__parameters': {'seed': 7}}}))
    configured(monkeypatch, **given)  # a key the profile does not set still works there


@pytest.mark.parametrize('namespace', ['', 'r1'])
def test_a_full_name_section_the_profile_would_hide_stops_the_launch(
    monkeypatch, tmp_path, namespace
):
    """A full-name section seen before '/**' is applied first: its robot.* key is refused."""
    full = f'/{namespace}/sim_robot_node'.replace('//', '/')
    robot = tmp_path / 'robot.yaml'
    sections = {full: {'ros__parameters': {'robot': {'base_height': 0.5}}}}
    sections['/**'] = {'ros__parameters': {'robot': {'base_height': 0.4}}}
    robot.write_text(yaml.safe_dump(sections, sort_keys=False))
    given = {'robot_params': str(robot), 'ros_namespace': namespace}
    with pytest.raises(ValueError, match=rf"robot\.base_height under '{full}'.*robot file"):
        configured(monkeypatch, **given)
    robot.write_text(yaml.safe_dump(dict(reversed(sections.items())), sort_keys=False))
    configured(monkeypatch, **given)  # seen after '/**': applied after it, so it wins


def test_the_refusal_says_where_to_put_the_key(monkeypatch, tmp_path):
    """The error names the section and says: the robot file, or '/**' in a later file."""
    extra = tmp_path / 'extra.yaml'
    own = {'robot': {'limits': {'max_vx': 0.3}}}
    extra.write_text(yaml.safe_dump({'/**/sim_robot_node': {'ros__parameters': own}}))
    with pytest.raises(ValueError) as refused:
        configured(monkeypatch, params_file=str(extra))
    message = str(refused.value)
    assert "robot.limits.max_vx under '/**/sim_robot_node'" in message
    assert 'robot file' in message and "'/**' in a later file" in message


@pytest.mark.parametrize(
    ('namespace', 'section', 'refused'),
    [
        ('r1', '/*/sim_robot_node', True),
        ('r1', '*/sim_robot_node', True),
        ('r1', '/r1/*', True),
        ('r1', '/**/*', True),
        ('r1', '/*/**/sim_robot_node', True),
        ('', '/*', True),
        ('', 'sim_robot_node', True),
        ('', '/*/sim_robot_node', False),  # '*' is one name, never none
        ('r1', '/r2/*', False),
        ('r1', '/*', False),
    ],
)
def test_a_wildcard_section_the_profile_would_hide_stops_the_launch(
    monkeypatch, tmp_path, namespace, section, refused
):
    """A section that matches the node under rcl's wildcards ('*' one name, '**' any) counts."""
    robot = tmp_path / 'robot.yaml'
    sections = {section: {'ros__parameters': {'robot': {'base_height': 0.5}}}}
    sections['/**'] = {'ros__parameters': {'robot': {'base_height': 0.4}}}
    robot.write_text(yaml.safe_dump(sections, sort_keys=False))
    given = {'robot_params': str(robot), 'ros_namespace': namespace}
    if refused:
        with pytest.raises(ValueError, match=rf"robot\.base_height under '{re.escape(section)}'"):
            configured(monkeypatch, **given)
    else:
        configured(monkeypatch, **given)  # not this node's section: nothing is hidden


@pytest.mark.parametrize(
    ('outer', 'shown'), [('/*', '/*/sim_robot_node'), ('r1', 'r1/sim_robot_node')]
)
def test_a_nested_section_the_profile_would_hide_stops_the_launch(
    monkeypatch, tmp_path, outer, shown
):
    """rcl joins nested keys into one section name ('/*': sim_robot_node:): that one counts too."""
    robot = tmp_path / 'robot.yaml'
    own = {'sim_robot_node': {'ros__parameters': {'robot': {'base_height': 0.5}}}}
    sections = {outer: own, '/**': {'ros__parameters': {'robot': {'base_height': 0.4}}}}
    robot.write_text(yaml.safe_dump(sections, sort_keys=False))
    given = {'robot_params': str(robot), 'ros_namespace': 'r1'}
    with pytest.raises(ValueError, match=rf"robot\.base_height under '{re.escape(shown)}'"):
        configured(monkeypatch, **given)
    robot.write_text(yaml.safe_dump(dict(reversed(sections.items())), sort_keys=False))
    configured(monkeypatch, **given)  # seen after '/**': applied after it, so it wins


@pytest.mark.parametrize('hider', ['/*/sim_robot_node', '/**/*', '/r1/sim_robot_node'])
@pytest.mark.parametrize('section', ['/**', '/**/sim_robot_node'])
def test_a_wildcard_section_of_the_profile_hides_a_later_override(
    monkeypatch, tmp_path, hider, section
):
    """Not only '/**': any section that matches the node and is applied later hides a key."""
    robot, extra = tmp_path / 'robot.yaml', tmp_path / 'extra.yaml'
    sections = {'/**': {'ros__parameters': {'robot': {'base_height': 0.4}}}}
    sections[hider] = {'ros__parameters': {'robot': {'driver': {'namespace': 'a'}}}}
    robot.write_text(yaml.safe_dump(sections, sort_keys=False))
    own = {'seed': 7, 'robot': {'driver': {'namespace': 'b'}}}
    extra.write_text(yaml.safe_dump({section: {'ros__parameters': own}}))
    given = {'robot_params': str(robot), 'params_file': str(extra), 'ros_namespace': 'r1'}
    pattern = rf"robot\.driver\.namespace under '{re.escape(section)}'.*'{re.escape(hider)}'"
    with pytest.raises(ValueError, match=pattern) as refused:
        configured(monkeypatch, **given)
    assert 'seed' not in str(refused.value) and str(robot) in str(refused.value)
    extra.write_text(yaml.safe_dump({hider: {'ros__parameters': own}}))
    configured(monkeypatch, **given)  # laid over the same section: it wins


def test_a_later_specific_section_of_the_same_file_still_wins(monkeypatch, tmp_path):
    """Within one file a node section after '/**' overrides it: nothing is refused."""
    robot = tmp_path / 'robot.yaml'
    sections = {'/**': {'ros__parameters': {'robot': {'base_height': 0.4}}}}
    sections['/*/sim_robot_node'] = {'ros__parameters': {'robot': {'base_height': 0.5}}}
    robot.write_text(yaml.safe_dump(sections, sort_keys=False))
    configured(monkeypatch, robot_params=str(robot), ros_namespace='r1')
