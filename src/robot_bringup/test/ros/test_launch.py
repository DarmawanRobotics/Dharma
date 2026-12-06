"""The launch files: arguments, composition into scoped includes, merged parameters."""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import shutil
import subprocess

from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import pytest
import yaml

from robot_bringup import bringup, launch_utils, stack, tmux

ROOT = Path(__file__).resolve().parents[2]
# Every measured field set; the template's config/robot.yaml has none, so it does not launch.
MEASURED_ROBOT = str(ROOT / 'test' / 'measured_robot.yaml')
CONTRACT = {'params_file', 'robot_params', 'use_sim_time', 'log_level'}
# dharma_health's defaults as the stub share serves them (config/health_params.yaml).
HEALTH = {
    'sensors': {'topics': ['/livox/lidar:5.0', '/Odometry:8.0']},
    'degradation': {'rules': ['sensor:/livox/lidar=0.5', 'sensor:/Odometry=0.5', 'tf:*=0.5']},
}
STUB = """from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription([])
"""


def load_launch(name: str):
    """Import launch/<name> as a module."""
    module_name = name.split('.', maxsplit=1)[0]
    spec = importlib.util.spec_from_file_location(module_name, ROOT / 'launch' / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


real_share = launch_utils.get_package_share_directory


# The robot file context() passes by default; the packages fixture sets today's robot.
DEFAULT = {'robot_params': MEASURED_ROBOT}


@pytest.fixture
def packages(tmp_path, monkeypatch, template_robot):
    """Serve robot_bringup from the source tree and the other packages from stub shares."""

    def share(package, *path):
        if package == launch_utils.PACKAGE:
            return str(ROOT.joinpath(*path))
        root = tmp_path / 'share' / package
        (root / 'launch').mkdir(parents=True, exist_ok=True)
        target = root.joinpath(*path)
        if package.startswith('dharma_') and target.suffix == '.py':
            target.write_text(STUB)
        installed = Path(real_share(package)).joinpath(*path) if 'presets' in path else None
        if installed is not None and installed.is_file():  # the estimator preset
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(installed, target)
        if package == 'dharma_health' and target.name == 'health_params.yaml':
            target.parent.mkdir(parents=True, exist_ok=True)
            section = f'/**/{stack.HEALTH_NODE}'  # dharma_health keys its defaults '/**/<node>'
            target.write_text(yaml.safe_dump({section: {'ros__parameters': HEALTH}}))
        if package == stack.SIM[0] and target.name == 'robot.yaml':  # the simulated robot
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(MEASURED_ROBOT, target)
        return str(target)

    monkeypatch.setattr(launch_utils, 'share', share)
    monkeypatch.setitem(DEFAULT, 'robot_params', template_robot)  # the template, measured
    return tmp_path


def context(**arguments) -> LaunchContext:
    """Return a launch context with the declared defaults of robot.launch.py and arguments."""
    ctx = LaunchContext()
    defaults = {n: default for n, (_, default, _) in launch_utils.ARGUMENTS.items()}
    defaults['robot_params'] = DEFAULT['robot_params']
    ctx.launch_configurations.update({**defaults, **arguments})
    return ctx


def includes(actions) -> list:
    """Return the package launch files the actions include, in order."""
    out = []
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                out.append(Path(source.location).parent.parent.name)
    return out


def visible_arguments(group: GroupAction, caller: dict) -> set:
    """Return the caller's launch configurations the include of a group still sees."""
    ctx = LaunchContext()
    ctx.launch_configurations.update(caller)
    for sub in group.get_sub_entities():
        if isinstance(sub, IncludeLaunchDescription):
            return set(caller) & set(ctx.launch_configurations)
        if 'LaunchConfiguration' in type(sub).__name__:  # push, reset, unset (not environment)
            sub.visit(ctx)
    raise AssertionError('no include')


def text(value) -> str:
    """Return the text of a launch argument name or value."""
    return perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(value))


def include_arguments(actions, package: str = '') -> dict:
    """Return the arguments of a package's include; no package: of the first include."""
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                if not package or Path(source.location).parent.parent.name == package:
                    return {text(k): text(v) for k, v in sub.launch_arguments}
    raise AssertionError(f'no include of {package or "a package"}')


def merged_parameters(actions) -> dict:
    """Return the merged parameter file passed to the package launches."""
    return bringup.load_params(include_arguments(actions)['params_file'])


def test_arguments_of_both_launch_files():
    robot = {a.name for a in load_launch('robot.launch.py').generate_launch_description()
             .get_launch_arguments()}  # fmt: skip
    sim = {a.name for a in load_launch('sim.launch.py').generate_launch_description()
           .get_launch_arguments()}  # fmt: skip
    assert CONTRACT | {'robot_ns', 'robot_driver', 'odometry', 'site', 'sites_dir'} <= robot
    assert CONTRACT | {'world', 'scenario', 'rviz', 'site'} <= sim
    assert not {'robot_driver', 'odometry'} & sim


def test_robot_launch_composes_the_stack(packages):
    actions = load_launch('robot.launch.py').launch_setup(context())
    assert includes(actions) == [stack.COMPONENTS[c][0] for c in stack.COMPONENTS]
    assert isinstance(actions[0], LogInfo)
    caller = {**context().launch_configurations, 'world': 'hall'}
    for group in (a for a in actions if isinstance(a, GroupAction)):
        # Only the explicit arguments reach a package launch (Foxy too: no forwarding=False).
        assert visible_arguments(group, caller) == set()


def test_merged_parameters_name_the_started_nodes(packages):
    actions = load_launch('robot.launch.py').launch_setup(context())
    data = merged_parameters(actions)
    params = data[stack.HEALTH_NODE]['ros__parameters']
    assert '/control_mux_node' in params['nodes']['expected']
    assert '' not in params['nodes']['expected']
    assert data['control_mux_node']['ros__parameters']['use_health_limit'] is True


def test_params_file_overrides_the_stack_file(packages, tmp_path):
    extra = tmp_path / 'site.yaml'
    extra.write_text(yaml.safe_dump({'control_mux_node': {'ros__parameters': {'mode': 'remote'}}}))
    actions = load_launch('robot.launch.py').launch_setup(context(params_file=str(extra)))
    control = merged_parameters(actions)['control_mux_node']['ros__parameters']
    assert control['mode'] == 'remote'
    assert control['use_health_limit'] is True


def test_shared_overrides_are_flagged(packages, tmp_path):
    extra = tmp_path / 'site.yaml'
    extra.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'sites_dir': '/data/sites'}}}))
    actions = load_launch('robot.launch.py').launch_setup(context(params_file=str(extra)))
    notes = [text(a.msg) for a in actions if isinstance(a, LogInfo)]
    assert any('sites_dir' in n and 'Foxy' in n for n in notes), notes


def one_lidar_robot(tmp_path, name: str) -> Path:
    """Return an example robot file cut down to its first LiDAR."""
    data = bringup.load_params(str(ROOT / 'test' / 'unit' / 'data' / f'{name}.yaml'))
    sensors = data['/**']['ros__parameters']['robot']['sensors']
    first = sensors['lidars'][0]
    sensors['lidars'] = [first]
    sensors['lidar'] = {first: sensors['lidar'][first]}
    path = tmp_path / f'{name}_one.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def test_robot_file_facts_the_launch_does_not_use_are_flagged(packages, tmp_path, template_robot):
    robot = one_lidar_robot(tmp_path, 'livox3')
    actions = load_launch('robot.launch.py').launch_setup(context(robot_params=str(robot)))
    notes = [text(a.msg) for a in actions if isinstance(a, LogInfo)]
    assert any('robot.driver.namespace ""' in n and 'robot_ns:=robot' in n for n in notes), notes
    assert not [n for n in notes if 'cmd_vel_type' in n], notes  # the mux publishes either type
    assert any('"bringup" run: not used yet' in n for n in notes), notes
    shipped = load_launch('robot.launch.py').launch_setup(context(robot_params=template_robot))
    assert not [a for a in shipped if isinstance(a, LogInfo) and 'robot file' in text(a.msg)]


def test_invalid_arguments_stop_the_launch(packages):
    launch = load_launch('robot.launch.py')
    with pytest.raises(bringup.BringupError, match='start_mapping'):
        launch.launch_setup(context(start_mapping='true'))
    with pytest.raises(bringup.BringupError, match='odometry'):
        launch.launch_setup(context(odometry='gmapping'))
    with pytest.raises(bringup.BringupError, match='params_file'):
        launch.launch_setup(context(params_file='/nonexistent.yaml'))


def test_driver_include(packages):
    launch = load_launch('robot.launch.py')
    with pytest.raises(bringup.BringupError, match='does not exist'):
        launch.launch_setup(context(robot_driver='my_driver'))
    driver = packages / 'share' / 'my_driver' / 'launch' / 'bringup.launch.py'
    driver.parent.mkdir(parents=True, exist_ok=True)
    driver.write_text(STUB)
    actions = launch.launch_setup(context(robot_driver='my_driver'))
    assert includes(actions)[0] == 'my_driver'


def test_sim_launch_adds_the_simulator(packages):
    launch = load_launch('sim.launch.py')
    defaults = {**launch.SIM_DEFAULTS, 'world': '', 'scenario': '', 'rviz': 'false'}
    actions = launch.launch_setup(context(**defaults))
    assert includes(actions)[0] == 'dharma_sim'
    data = merged_parameters(actions)
    assert data['lidar_sector_node']['ros__parameters']['input']['type'] == 'pointcloud2'
    expected = data[stack.HEALTH_NODE]['ros__parameters']['nodes']['expected']
    assert '/sim_robot_node' in expected
    assert '/fastlio_mapping_node' not in expected


def test_the_template_robot_file_alone_stops_the_robot_launch(packages):
    with pytest.raises(bringup.BringupError, match='measured') as error:
        load_launch('robot.launch.py').launch_setup(context(robot_params=''))
    assert 'robot.limits.max_decel' in str(error.value)


def test_sim_launch_takes_the_simulated_robot_by_default(packages):
    launch = load_launch('sim.launch.py')
    defaults = {**launch.SIM_DEFAULTS, 'world': '', 'scenario': '', 'rviz': 'false'}
    actions = launch.launch_setup(context(**defaults, robot_params=''))
    expected = launch_utils.share(stack.SIM[0], 'config', 'robot.yaml')
    assert include_arguments(actions)['robot_params'] == expected


def health_topics(actions) -> list:
    """Return the health monitor's sensors.topics of the merged parameter file."""
    return merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']['sensors']['topics']


def test_health_watches_the_battery_of_robot_ns(packages):
    launch = load_launch('sim.launch.py')
    sim = {**launch.SIM_DEFAULTS, 'world': '', 'scenario': '', 'rviz': 'false'}
    for name, extra in (('robot.launch.py', {}), ('sim.launch.py', sim)):
        actions = load_launch(name).launch_setup(context(**extra, robot_ns='foo'))
        topics = health_topics(actions)
        assert '/foo/battery:0.5:0' in topics, name
        assert not [t for t in topics if t.startswith('/robot/battery')], name


def test_a_listed_battery_entry_is_kept(packages, tmp_path):
    extra = tmp_path / 'site.yaml'
    topics = ['/livox/lidar:5.0', '/robot/battery:0.2:0']
    params = {'sensors': {'topics': topics}}
    extra.write_text(yaml.safe_dump({stack.HEALTH_NODE: {'ros__parameters': params}}))
    actions = load_launch('robot.launch.py').launch_setup(context(params_file=str(extra)))
    assert health_topics(actions) == [*topics, '/Odometry:8.0']  # the robot file adds odometry


def test_health_follows_the_robot_file_not_the_package_defaults(packages):
    robot = ROOT / 'test' / 'unit' / 'data' / 'ouster1.yaml'
    actions = load_launch('robot.launch.py').launch_setup(
        context(robot_params=str(robot), odometry='external')
    )
    params = merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']
    assert params['sensors']['topics'] == [
        '/ouster/points:5.0',
        '/lio/odometry:8.0',
        '/robot/battery:0.5:0',
    ]
    assert params['degradation']['rules'] == [
        'tf:*=0.5',
        'sensor:/ouster/points=0.5',
        'sensor:/lio/odometry=0.5',
    ]


def test_the_robot_file_picks_the_estimator(packages):
    launch = load_launch('robot.launch.py')
    robot = ROOT / 'test' / 'unit' / 'data' / 'ouster1.yaml'  # method "": none started
    actions = launch.launch_setup(context(robot_params=str(robot)))
    assert include_arguments(actions, 'dharma_odometry')['method'] == 'external'
    params = merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']
    assert '/fastlio_mapping_node' not in params['nodes']['expected']
    assert params['tf']['edges'] == ['lio_init->lio_body']
    notes = [text(a.msg) for a in actions if isinstance(a, LogInfo)]
    assert not [n for n in notes if 'robot.odometry.method' in n], notes
    shipped = launch.launch_setup(context())
    assert include_arguments(shipped, 'dharma_odometry')['method'] == 'fast_lio'
    chosen = launch.launch_setup(context(robot_params=str(robot), odometry='leg_kilo'))
    assert include_arguments(chosen, 'dharma_odometry')['method'] == 'leg_kilo'
    notes = [text(a.msg) for a in chosen if isinstance(a, LogInfo)]
    assert any('robot.odometry.method ""' in n and 'odometry:=leg_kilo' in n for n in notes)


def test_robot_launch_wires_the_estimator_preset(packages):
    actions = load_launch('robot.launch.py').launch_setup(context())
    data = merged_parameters(actions)
    lio = data['fastlio_mapping_node']['ros__parameters']['common']
    assert (lio['lid_topic'], lio['imu_topic']) == ('/livox/lidar', '/livox/imu')
    localization = data['localization_node']['ros__parameters']
    assert (localization['lio_odom_frame'], localization['imu_frame']) == (
        'camera_init',
        'livox_imu_frame',
    )
    # The preset's node sections ('<node>' or '/**/<node>') merge into one section per node.
    assert data['odometry_monitor_node']['ros__parameters']['restart']['at_origin'] is True
    assert not [k for k in data if k != '/**' and '/' in k], list(data)
    notes = [text(a.msg) for a in actions if isinstance(a, LogInfo)]
    assert not [n for n in notes if 'no node is called' in n], notes
    arguments = include_arguments(actions, 'dharma_odometry')
    robot = bringup.load_params(arguments['robot_params'])['/**']['ros__parameters']['robot']
    assert robot['odometry']['topic'] == '/Odometry'  # the preset's, for every node
    assert 'wait_still' not in arguments


def test_a_file_that_sets_a_derived_key_wins_with_a_warning(packages, tmp_path):
    extra = tmp_path / 'site.yaml'
    params = {'grid_mapper_node': {'ros__parameters': {'cloud_topic': '/my/cloud'}}}
    extra.write_text(yaml.safe_dump(params))
    actions = load_launch('robot.launch.py').launch_setup(context(params_file=str(extra)))
    assert merged_parameters(actions)['grid_mapper_node']['ros__parameters'] == {
        'cloud_topic': '/my/cloud'
    }
    notes = [text(a.msg) for a in actions if isinstance(a, LogInfo)]
    assert any('grid_mapper_node cloud_topic' in n and 'robot file' in n for n in notes), notes


def test_a_robot_without_an_imu_starts_the_estimator_without_the_still_gate(packages, tmp_path):
    data = bringup.load_params(str(ROOT / 'test' / 'unit' / 'data' / 'ouster1.yaml'))
    robot = data['/**']['ros__parameters']['robot']
    robot['sensors']['imus'] = ['']
    del robot['sensors']['imu']
    robot['odometry']['imu'] = ''
    path = tmp_path / 'no_imu.yaml'
    path.write_text(yaml.safe_dump(data))
    actions = load_launch('robot.launch.py').launch_setup(
        context(robot_params=str(path), odometry='external')
    )
    assert include_arguments(actions, 'dharma_odometry')['wait_still'] == 'false'


def test_an_estimator_without_a_preset_needs_its_outputs_in_the_robot_file(packages):
    gap = r'presets/leg_kilo\.yaml.*robot\.odometry\.topic, world_frame, body_frame'
    with pytest.raises(bringup.BringupError, match=gap):
        load_launch('robot.launch.py').launch_setup(context(odometry='leg_kilo'))


def test_the_tmux_layout_gets_the_files_and_estimator_of_the_launch(packages):
    robot = ROOT / 'test' / 'unit' / 'data' / 'ouster1.yaml'  # method "": none started
    lines, _ = tmux.exports(context(robot_params=str(robot)).launch_configurations.get)
    shell = {k: v.strip("'") for k, v in (line.split('=', 1) for line in lines)}
    assert 'method:=external' in shell['ODOMETRY_ARGS'].split(), shell
    files = dict(a.split(':=', 1) for a in shell['BRINGUP_ARGS'].split())
    lidar = bringup.load_params(files['params_file'])['lidar_sector_node']['ros__parameters']
    assert lidar['input']['type'] == 'pointcloud2'  # derived from the robot file


def test_several_lidars_stop_the_robot_launch(packages):
    robot = ROOT / 'test' / 'unit' / 'data' / 'airy2.yaml'
    with pytest.raises(bringup.BringupError, match=r'robot\.sensors\.lidars'):
        load_launch('robot.launch.py').launch_setup(context(robot_params=str(robot)))


@pytest.mark.skipif(shutil.which('ros2') is None, reason='ros2 CLI not available')
def test_show_args_smoke():
    """ros2 launch --show-args, when the package is installed (colcon test)."""
    try:
        launch_utils.get_package_share_directory(launch_utils.PACKAGE)
    except launch_utils.PackageNotFoundError:
        pytest.skip('robot_bringup is not installed')
    for name in ('robot.launch.py', 'sim.launch.py'):
        result = subprocess.run(
            ['ros2', 'launch', launch_utils.PACKAGE, name, '--show-args'],
            capture_output=True,
            text=True,
            timeout=60,
            env={**os.environ, 'ROS_LOG_DIR': '/tmp'},
            check=False,
        )
        assert result.returncode == 0, result.stderr
        assert 'robot_params' in result.stdout
