"""Launch file: set arguments win over the package defaults on every distro (Foxy too)."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import re

from launch import LaunchContext
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node, PushRosNamespace
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl

ROOT = Path(__file__).resolve().parents[2]
NODES = (
    'planner_node',
    'path_loader_node',
    'path_follower_node',
    'obstacle_avoidance_node',
    'docking_node',
)


def load_launch():
    """Import launch/navigation.launch.py as a module."""
    path = ROOT / 'launch' / 'navigation.launch.py'
    spec = importlib.util.spec_from_file_location('navigation_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def share_with_defaults(tmp_path: Path, extra: dict) -> str:
    """Return a share directory whose defaults are the package's plus extra in every node."""
    defaults = yaml.safe_load((ROOT / 'config' / 'navigation_params.yaml').read_text())
    for section in defaults.values():
        section['ros__parameters'].update(extra)
    config = tmp_path / 'share' / 'config'
    config.mkdir(parents=True)
    (config / 'navigation_params.yaml').write_text(yaml.safe_dump(defaults))
    return str(config.parent)


def launched(launch, arguments: dict, namespace: str = '') -> dict:
    """Run the launch file's node setup; return {node name: --params-file paths}."""
    context = LaunchContext()
    arguments = {'docking': 'true', **arguments}  # every node, docking_node included
    for argument in launch.generate_launch_description().get_launch_arguments():
        value = arguments.get(argument.name, argument.default_value[0].text)
        context.launch_configurations[argument.name] = value
    if namespace:
        PushRosNamespace(namespace).execute(context)  # as a group around the include does
    actions = [a for a in launch._nodes(context) if isinstance(a, Node)]
    assert len(actions) == len(NODES)  # in the order of NODES
    files = {}
    for name, action in zip(NODES, actions):
        action._perform_substitutions(context)  # writes the dicts as launch_ros does
        texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
        files[name] = [texts[i + 1] for i, t in enumerate(texts) if t == '--params-file']
    return files


def effective(name: str, files: list, names: tuple, namespace: str = '') -> dict:
    """Return the values rcl gives a node started with these parameter files."""
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            name,
            namespace=namespace or None,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        values = {n: probe.get_parameter(n).value for n in names}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def test_the_launch_file_parses_no_boolean_itself():
    """T6: dharma_utils.ros.launch reads the booleans and assembles the parameters."""
    launch = load_launch()
    assert not hasattr(launch, 'overrides') and not hasattr(launch, 'parameters')
    text = (ROOT / 'launch' / 'navigation.launch.py').read_text()
    assert not re.search(r"(==|!=|\bin)\s*[(\[{]?\s*'true'", text)  # no comparison with 'true'


def test_on_means_true_and_a_word_that_is_not_a_boolean_stops_the_launch(tmp_path, monkeypatch):
    launch = load_launch()
    share = share_with_defaults(tmp_path, {'use_sim_time': False})
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda package: share)
    files = launched(launch, {'use_sim_time': 'on'})
    assert effective('planner_node', files['planner_node'], ('use_sim_time',)) == {
        'use_sim_time': True
    }
    with pytest.raises(ValueError, match='use_sim_time'):
        launched(launch, {'use_sim_time': 'maybe'})


def test_a_missing_parameter_file_stops_the_launch(tmp_path):
    with pytest.raises(FileNotFoundError, match=r'nope\.yaml'):
        launched(load_launch(), {'params_file': str(tmp_path / 'nope.yaml')})


def test_set_argument_wins_over_the_defaults_file(tmp_path, monkeypatch):
    """use_sim_time:=true beats use_sim_time: false in each node's section of the defaults."""
    launch = load_launch()
    share = share_with_defaults(tmp_path, {'use_sim_time': False})
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda package: share)
    files = launched(launch, {'use_sim_time': 'true'})
    assert sorted(files) == sorted(NODES)
    for name in NODES:
        assert effective(name, files[name], ('use_sim_time',)) == {'use_sim_time': True}
    kept = effective('planner_node', files['planner_node'], ('monitor.max_replans',))
    assert kept == {'monitor.max_replans': 5}  # the rest of the defaults stays


def test_empty_argument_keeps_the_files(tmp_path, monkeypatch):
    """No use_sim_time:= leaves the defaults; a params_file section beats the defaults."""
    launch = load_launch()
    share = share_with_defaults(tmp_path, {'use_sim_time': True})
    params = tmp_path / 'params.yaml'
    section = {'ros__parameters': {'costmap.margin': 0.3}}
    params.write_text(yaml.safe_dump({'planner_node': section}))
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda package: share)
    files = launched(launch, {'params_file': str(params)})
    names = ('use_sim_time', 'costmap.margin')
    assert effective('planner_node', files['planner_node'], names) == {
        'use_sim_time': True,
        'costmap.margin': 0.3,
    }


def test_arguments_of_the_launch_contract():
    """params_file, robot_params, use_sim_time and log_level, like every Dharma package."""
    names = {a.name for a in load_launch().generate_launch_description().get_launch_arguments()}
    assert {'params_file', 'robot_params', 'use_sim_time', 'log_level'} <= names
    assert {'battery_topic', 'odom_topic'} <= names


def test_sites_dir_argument_reaches_the_route_loader(tmp_path):
    """sites_dir:=/s is the directory path_loader_node loads routes from."""
    files = launched(load_launch(), {'sites_dir': '/s'})
    values = effective('path_loader_node', files['path_loader_node'], ('sites_dir',))
    assert values == {'sites_dir': '/s'}


def test_sites_dir_default_is_the_one_of_dharma_utils():
    """The default lives in dharma_utils.io only: the dataclass uses it, no file restates it."""
    from dharma_navigation.core.config.loader import LoaderConfig
    from dharma_utils.io import SITES_DIR

    assert LoaderConfig().sites_dir is SITES_DIR
    defaults = yaml.safe_load((ROOT / 'config' / 'navigation_params.yaml').read_text())
    assert 'sites_dir' not in defaults['/**/path_loader_node']['ros__parameters']
    argument = {
        a.name: a for a in load_launch().generate_launch_description().get_launch_arguments()
    }['sites_dir']
    assert argument.default_value[0].text == ''  # empty: the node's default


def nodes_started(arguments: dict) -> list:
    """Return the names of the nodes the launch file starts with these arguments."""
    launch = load_launch()
    context = LaunchContext()
    for argument in launch.generate_launch_description().get_launch_arguments():
        value = arguments.get(argument.name, argument.default_value[0].text)
        context.launch_configurations[argument.name] = value
    names = []
    for action in [a for a in launch._nodes(context) if isinstance(a, Node)]:
        action._perform_substitutions(context)  # Foxy has no node_executable
        names.append(action.node_name.split('/')[-1])
    return names


def test_docking_node_is_off_by_default():
    """docking_node starts only with docking:=true; the default (false) and false leave it out."""
    assert nodes_started({}) == list(NODES[:-1])
    assert nodes_started({'docking': 'false'}) == list(NODES[:-1])
    assert nodes_started({'docking': 'true'}) == list(NODES)
    with pytest.raises(ValueError, match='docking'):
        nodes_started({'docking': 'maybe'})


def flat(values: dict, prefix: str = '') -> dict:
    """Return the dotted parameter names of a ros__parameters mapping with their values."""
    found = {}
    for key, value in values.items():
        if isinstance(value, dict):
            found.update(flat(value, f'{prefix}{key}.'))
        else:
            found[f'{prefix}{key}'] = value
    return found


def test_every_node_section_of_the_defaults_matches_any_namespace():
    """The defaults key each node '/**/<node>', so the stack runs under a namespace."""
    data = yaml.safe_load((ROOT / 'config' / 'navigation_params.yaml').read_text())
    # '/**' first: rcl applies the sections in the order their names first appear
    assert next(iter(data)) == '/**'
    assert set(data) == {'/**', *(f'/**/{name}' for name in NODES)}


@pytest.mark.parametrize('foxy', [False, True], ids=['distro', 'foxy-copies'])
def test_a_namespaced_node_reads_the_defaults(monkeypatch, foxy):
    """Under PushRosNamespace('robot1') every node gets its section of the defaults file."""
    if foxy:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    data = yaml.safe_load((ROOT / 'config' / 'navigation_params.yaml').read_text())
    arguments = {'docking': 'true', 'use_sim_time': 'true', 'sites_dir': '/s'}
    files = launched(load_launch(), arguments, namespace='robot1')
    for name in NODES:
        expected = flat(data[f'/**/{name}']['ros__parameters'])
        assert expected, name
        expected['use_sim_time'] = True  # the launch arguments win in a namespace too
        if name == 'path_loader_node':
            expected['sites_dir'] = '/s'
        assert effective(name, files[name], tuple(expected), '/robot1') == expected, name


def test_an_override_under_the_full_name_beats_the_defaults_in_a_namespace(tmp_path):
    """A params_file value under /robot1/planner_node wins over the '/**/planner_node' default."""
    params = tmp_path / 'params.yaml'
    section = {'ros__parameters': {'costmap.margin': 0.3}}
    params.write_text(yaml.safe_dump({'/robot1/planner_node': section}))
    files = launched(load_launch(), {'params_file': str(params)}, namespace='robot1')
    names = ('costmap.margin', 'monitor.max_replans')
    values = effective('planner_node', files['planner_node'], names, '/robot1')
    assert values == {'costmap.margin': 0.3, 'monitor.max_replans': 5}


def test_on_foxy_a_file_naming_a_namespaced_node_twice_stops_the_launch(tmp_path, monkeypatch):
    """Foxy copies: '/**/planner_node' and '/robot1/planner_node' in one file are refused."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    params = tmp_path / 'params.yaml'
    section = {'ros__parameters': {'costmap.margin': 0.3}}
    twice = {'/**/planner_node': section, '/robot1/planner_node': section}
    params.write_text(yaml.safe_dump(twice))
    with pytest.raises(ValueError, match='both name /robot1/planner_node'):
        launched(load_launch(), {'params_file': str(params)}, namespace='robot1')
