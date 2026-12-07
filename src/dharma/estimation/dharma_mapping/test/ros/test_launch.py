"""#10: empty launch arguments never override a value from a params file."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest
import rclpy
import yaml

from dharma_utils.ros import compat

ROOT = Path(__file__).resolve().parents[2]
LAUNCH = ROOT / 'launch' / 'mapping.launch.py'


@pytest.fixture(scope='module')
def launch():
    pytest.importorskip('launch_ros')
    spec = importlib.util.spec_from_file_location('mapping_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def plain(tmp_path):
    """Return a defaults file without '/**' sections, which every distro passes on as it is."""
    default = tmp_path / 'default.yaml'
    default.write_text('{}\n')
    return str(default)


def test_empty_arguments_add_no_overrides(launch, plain, tmp_path):
    params = tmp_path / 'site.yaml'
    params.write_text('site_manager_node:\n  ros__parameters:\n    site: lobby\n')
    empty = {'sites_dir': '', 'site': '', 'start_mapping': '', 'use_sim_time': ''}
    for node in launch.NODES:
        assert launch.compose(plain, ['', str(params)], empty, node) == [
            plain,
            str(params),
        ]


def test_set_arguments_override_their_nodes_only(launch, plain):
    values = {'sites_dir': '/data/sites', 'site': 'hall', 'start_mapping': 'true'}
    manager = launch.compose(plain, [], values, 'site_manager_node')
    assert manager[-1] == {'sites_dir': '/data/sites', 'site': 'hall', 'start_mapping': True}
    mapper = launch.compose(plain, [], {**values, 'use_sim_time': 'true'}, 'grid_mapper_node')
    assert mapper[-1] == {'sites_dir': '/data/sites', 'use_sim_time': True}


def test_booleans_take_every_word_the_stack_accepts(launch, plain):
    """T6: start_mapping:=yes and use_sim_time:=1 mean true, as in every Dharma launch file."""
    values = {'start_mapping': 'yes', 'use_sim_time': '1'}
    manager = launch.compose(plain, [], values, 'site_manager_node')
    assert manager[-1] == {'start_mapping': True, 'use_sim_time': True}
    mapper = launch.compose(plain, [], {'use_sim_time': 'off'}, 'grid_mapper_node')
    assert mapper[-1] == {'use_sim_time': False}


@pytest.mark.parametrize('argument', ['start_mapping', 'use_sim_time'])
def test_a_word_that_is_not_a_boolean_fails_the_launch(launch, plain, argument):
    with pytest.raises(ValueError, match=argument):
        launch.compose(plain, [], {argument: 'ture'}, 'site_manager_node')


def test_missing_params_file_fails_the_launch(launch, tmp_path):
    with pytest.raises(FileNotFoundError):
        launch.compose(plain, [str(tmp_path / 'typo.yaml')], {}, 'grid_mapper_node')


def effective(parameters: list, node: str, names: tuple, tmp_path, namespace: str = '/') -> dict:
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
            namespace=namespace,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        values = {name: probe.get_parameter(name).value for name in names}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


@pytest.mark.parametrize('foxy', [False, True], ids=['this-distro', 'foxy-rewrite'])
@pytest.mark.parametrize('node', ['grid_mapper_node', 'site_manager_node', 'route_recorder_node'])
def test_defaults_and_arguments_reach_a_node_under_a_namespace(
    launch, node, foxy, tmp_path, monkeypatch
):
    """H10: '/**/<node>' defaults reach /robot1/<node> on every distro; arguments still win."""
    if foxy:  # the rewrite Foxy needs, forced on any distro
        monkeypatch.setattr(launch.dl, 'WILDCARD_SECTIONS', False)
    default = str(ROOT / 'config' / 'mapping_params.yaml')
    params = launch.compose(default, [], {'sites_dir': '/data/sites'}, node, '/robot1')
    data = yaml.safe_load(Path(default).read_text())[f'/**/{node}']['ros__parameters']
    names = tuple(name for name, value in data.items() if not isinstance(value, dict))
    read = effective(params, node, (*names, 'sites_dir'), tmp_path, '/robot1')
    assert read == {**{name: data[name] for name in names}, 'sites_dir': '/data/sites'}


@pytest.mark.parametrize('foxy', [False, True], ids=['this-distro', 'foxy-rewrite'])
def test_params_file_under_the_full_name_wins_under_a_namespace(
    launch, foxy, tmp_path, monkeypatch
):
    """README: a params_file section under the full name beats the defaults; plain does not."""
    if foxy:
        monkeypatch.setattr(launch.dl, 'WILDCARD_SECTIONS', False)
    default = str(ROOT / 'config' / 'mapping_params.yaml')
    params = tmp_path / 'robot1.yaml'
    params.write_text(
        yaml.safe_dump(
            {
                '/robot1/route_recorder_node': {'ros__parameters': {'min_spacing_m': 0.5}},
                'route_recorder_node': {'ros__parameters': {'output_path': '/plain'}},
            }
        )
    )
    entries = launch.compose(default, [str(params)], {}, 'route_recorder_node', '/robot1')
    names = ('min_spacing_m', 'output_path')
    read = effective(entries, 'route_recorder_node', names, tmp_path, '/robot1')
    assert read == {'min_spacing_m': 0.5, 'output_path': ''}


@pytest.mark.parametrize('foxy', [False, True], ids=['this-distro', 'foxy-rewrite'])
def test_params_file_under_the_wildcard_wins_under_a_namespace(
    launch, foxy, tmp_path, monkeypatch
):
    """README: a params_file section under /**/<node> beats the defaults on every distro."""
    if foxy:
        monkeypatch.setattr(launch.dl, 'WILDCARD_SECTIONS', False)
    default = str(ROOT / 'config' / 'mapping_params.yaml')
    params = tmp_path / 'any.yaml'
    section = {'ros__parameters': {'min_spacing_m': 0.5}}
    params.write_text(yaml.safe_dump({'/**/route_recorder_node': section}))
    entries = launch.compose(default, [str(params)], {}, 'route_recorder_node', '/robot1')
    read = effective(entries, 'route_recorder_node', ('min_spacing_m',), tmp_path, '/robot1')
    assert read == {'min_spacing_m': 0.5}


def test_the_launch_hands_each_node_the_pushed_namespace(launch, monkeypatch):
    """H10: under PushRosNamespace('robot1') Foxy gets each node's own defaults as '/**'."""
    from launch import LaunchContext

    monkeypatch.setattr(launch.dl, 'WILDCARD_SECTIONS', False)
    made = {}
    monkeypatch.setattr(launch.dl, 'node', lambda **kw: made.setdefault(kw['name'], kw))
    context = LaunchContext()
    arguments = {'params_file': '', 'robot_params': '', 'log_level': 'info', 'site': 'hall'}
    context.launch_configurations.update(
        {**arguments, 'sites_dir': '', 'start_mapping': '', 'use_sim_time': ''}
    )
    context.launch_configurations['ros_namespace'] = 'robot1'
    launch._nodes(context)
    package = yaml.safe_load((ROOT / 'config' / 'mapping_params.yaml').read_text())
    for node in launch.NODES:
        defaults = yaml.safe_load(Path(made[node]['parameters'][0]).read_text())
        # a file handed to one node reaches only that node, so '/**' is this node in any namespace
        assert defaults == {'/**': package[f'/**/{node}']}
    overrides = yaml.safe_load(Path(made['site_manager_node']['parameters'][1]).read_text())
    assert overrides == {'/robot1/site_manager_node': {'ros__parameters': {'site': 'hall'}}}


def test_set_arguments_win_over_the_defaults_file(launch, tmp_path):
    """Foxy: site:= beats site_manager_node's entry of the defaults file (rcl precedence)."""
    default = str(ROOT / 'config' / 'mapping_params.yaml')
    values = {'site': 'hall', 'start_mapping': 'true', 'sites_dir': ''}
    params = launch.compose(default, [], values, 'site_manager_node')
    names = ('site', 'start_mapping')
    assert effective(params, 'site_manager_node', names, tmp_path) == {
        'site': 'hall',
        'start_mapping': True,
    }
