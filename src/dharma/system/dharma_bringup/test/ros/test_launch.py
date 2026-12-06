"""The launch of a product: arguments, composition into scoped includes, merged parameters."""

from __future__ import annotations

from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import pytest
import yaml

from dharma_bringup import bringup, launch_utils, stack
from dharma_bringup import launch as product_launch
from dharma_utils.config import entries

PRODUCT = 'my_bringup'  # a stub product: its config/ is test/product/config
PRODUCT_ROOT = Path(__file__).resolve().parents[1] / 'product'
CONTRACT = {'params_file', 'robot_params', 'use_sim_time', 'log_level'}
# dharma_health's defaults as the stub share serves them (config/health_params.yaml).
HEALTH = {'sensors': {'topics': ['/livox/lidar:5.0', '/Odometry:8.0']}}
SIM = {'world': '', 'scenario': '', 'rviz': 'false'}
STUB = """from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription([])
"""


@pytest.fixture(autouse=True)
def hermetic(monkeypatch):
    """Unset the environment variables robot() reads, so the caller's environment is ignored."""
    for variable, _, _ in launch_utils.ARGUMENTS.values():
        if variable:
            monkeypatch.delenv(variable, raising=False)


@pytest.fixture
def packages(tmp_path, monkeypatch):
    """Serve the stub product from the test tree and the other packages from stub shares."""

    def share(package, *path):
        # The simulated robot of dharma_sim is the stub product's robot file.
        if package == PRODUCT or (package, *path) == (stack.SIM[0], 'config', 'robot.yaml'):
            return str(PRODUCT_ROOT.joinpath(*path))
        root = tmp_path / 'share' / package
        (root / 'launch').mkdir(parents=True, exist_ok=True)
        target = root.joinpath(*path)
        if package.startswith('dharma_') and target.suffix == '.py':
            target.write_text(STUB)
        if package == 'dharma_health' and target.name == 'health_params.yaml':
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(yaml.safe_dump({stack.HEALTH_NODE: {'ros__parameters': HEALTH}}))
        return str(target)

    monkeypatch.setattr(launch_utils, 'share', share)
    return tmp_path


def declared(description) -> dict:
    """Return the declared arguments of a launch description with their default text."""
    return {a.name: text(a.default_value) for a in description.get_launch_arguments()}


def run(description, **arguments) -> list:
    """Return the actions of a launch description for its declared defaults and arguments."""
    ctx = LaunchContext()
    ctx.launch_configurations.update({**declared(description), **arguments})
    setup = [e for e in description.entities if isinstance(e, OpaqueFunction)]
    assert len(setup) == 1
    return setup[0].execute(ctx)


def robot(**arguments) -> list:
    """Return the actions of the stub product's robot launch."""
    return run(product_launch.robot(PRODUCT), **arguments)


def sim(**arguments) -> list:
    """Return the actions of the stub product's simulator launch."""
    return run(product_launch.sim(PRODUCT), **arguments)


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


def merged_parameters(actions) -> dict:
    """Return the merged parameter file passed to the package launches."""
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                args = {text(k): text(v) for k, v in sub.launch_arguments}
                return bringup.load_params(args['params_file'])
    raise AssertionError('no include')


def notes(actions) -> list:
    """Return the logged lines of the actions."""
    return [text(a.msg) for a in actions if isinstance(a, LogInfo)]


def test_robot_launch_reads_the_configuration_of_the_named_package(packages, monkeypatch):
    product = packages / 'acme'
    (product / 'config').mkdir(parents=True)
    for name in ('robot.yaml', 'sim.yaml'):
        (product / 'config' / name).write_text((PRODUCT_ROOT / 'config' / name).read_text())
    overrides = {'control_mux_node': {'ros__parameters': {'mode': 'acme'}}}
    (product / 'config' / 'stack.yaml').write_text(yaml.safe_dump(overrides))
    served = launch_utils.share

    def share(package, *path):
        if package == 'acme_bringup':
            return str(product.joinpath(*path))
        return served(package, *path)

    monkeypatch.setattr(launch_utils, 'share', share)
    actions = run(product_launch.robot('acme_bringup'))
    data = merged_parameters(actions)
    assert data['control_mux_node']['ros__parameters']['mode'] == 'acme'
    assert any(n.startswith('acme_bringup: robot robot (omni)') for n in notes(actions))
    assert str(product / 'config' / 'robot.yaml') in notes(actions)[0]


def test_arguments_of_both_launch_files(packages):
    robot_args = set(declared(product_launch.robot(PRODUCT)))
    sim_args = set(declared(product_launch.sim(PRODUCT)))
    assert CONTRACT | {'robot_ns', 'robot_driver', 'odometry', 'site', 'sites_dir'} <= robot_args
    assert CONTRACT | {'world', 'scenario', 'rviz', 'site'} <= sim_args
    assert not {'robot_driver', 'odometry'} & sim_args


def test_argument_defaults_come_from_options(packages):
    """Each launch argument is a field of Options; its declared default is that field's default."""
    defaults = {
        e.name: stack.flag(e.default) if e.kind is bool else str(e.default)
        for e in entries(stack.Options)
    }
    assert declared(product_launch.robot(PRODUCT)) == defaults
    sim_args = declared(product_launch.sim(PRODUCT))
    for name in product_launch.SIM_ARGUMENTS:
        assert sim_args[name] == product_launch.sim_defaults().get(name, defaults[name]), name


def test_robot_reads_the_environment_and_sim_does_not(packages, monkeypatch):
    monkeypatch.setenv('ROBOT_NS', 'r2')
    assert declared(product_launch.robot(PRODUCT))['robot_ns'] == 'r2'
    assert '/r2/battery:0.5:0' in health_topics(robot())
    assert declared(product_launch.sim(PRODUCT))['robot_ns'] == ''  # the robot file's
    assert '/robot/battery:0.5:0' in health_topics(sim())


def test_keyword_defaults_of_the_product_launch(packages):
    assert declared(product_launch.robot(PRODUCT, log_level='debug'))['log_level'] == 'debug'
    sim_args = declared(product_launch.sim(PRODUCT, site='hall'))
    assert (sim_args['site'], sim_args['fiducials']) == ('hall', 'false')
    with pytest.raises(bringup.BringupError, match='robot_nss'):
        product_launch.robot(PRODUCT, robot_nss='r1')
    with pytest.raises(bringup.BringupError, match='odometry'):
        product_launch.sim(PRODUCT, odometry='fast_lio')


def test_robot_launch_composes_the_stack(packages):
    actions = robot()
    assert includes(actions) == [stack.COMPONENTS[c][0] for c in stack.COMPONENTS]
    assert isinstance(actions[0], LogInfo)
    caller = {**declared(product_launch.robot(PRODUCT)), 'world': 'hall'}
    for group in (a for a in actions if isinstance(a, GroupAction)):
        # Only the explicit arguments reach a package launch (Foxy too: no forwarding=False).
        assert visible_arguments(group, caller) == set()


def test_merged_parameters_name_the_started_nodes(packages):
    data = merged_parameters(robot())
    params = data[stack.HEALTH_NODE]['ros__parameters']
    assert '/control_mux_node' in params['nodes']['expected']
    assert '' not in params['nodes']['expected']
    assert data['control_mux_node']['ros__parameters']['use_health_limit'] is True


def test_params_file_overrides_the_stack_file(packages, tmp_path):
    extra = tmp_path / 'site.yaml'
    extra.write_text(yaml.safe_dump({'control_mux_node': {'ros__parameters': {'mode': 'remote'}}}))
    control = merged_parameters(robot(params_file=str(extra)))['control_mux_node']
    assert control['ros__parameters']['mode'] == 'remote'
    assert control['ros__parameters']['use_health_limit'] is True


def test_shared_overrides_are_flagged(packages, tmp_path):
    extra = tmp_path / 'site.yaml'
    extra.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'sites_dir': '/data/sites'}}}))
    lines = notes(robot(params_file=str(extra)))
    assert any('sites_dir' in n and 'Foxy' in n for n in lines), lines


def test_invalid_arguments_stop_the_launch(packages):
    with pytest.raises(bringup.BringupError, match='start_mapping'):
        robot(start_mapping='true')
    with pytest.raises(bringup.BringupError, match='odometry'):
        robot(odometry='gmapping')
    with pytest.raises(bringup.BringupError, match=r'fiducials_detector.*aruco, apriltag'):
        robot(fiducials_detector='chilitags')
    with pytest.raises(bringup.BringupError, match='params_file'):
        robot(params_file='/nonexistent.yaml')


def test_a_package_that_is_not_built_stops_the_launch(monkeypatch):
    monkeypatch.setattr(
        launch_utils,
        'get_package_share_directory',
        lambda package: (_ for _ in ()).throw(launch_utils.PackageNotFoundError(package)),
    )
    with pytest.raises(bringup.BringupError, match="'nowhere_bringup' is not built"):
        run(product_launch.robot('nowhere_bringup'))


def test_driver_include(packages):
    with pytest.raises(bringup.BringupError, match='does not exist'):
        robot(robot_driver='my_driver')
    driver = packages / 'share' / 'my_driver' / 'launch' / 'bringup.launch.py'
    driver.parent.mkdir(parents=True, exist_ok=True)
    driver.write_text(STUB)
    assert includes(robot(robot_driver='my_driver'))[0] == 'my_driver'


def test_sim_launch_adds_the_simulator(packages):
    actions = sim()
    assert includes(actions)[0] == 'dharma_sim'
    data = merged_parameters(actions)
    assert data['lidar_sector_node']['ros__parameters']['input']['type'] == 'pointcloud2'
    expected = data[stack.HEALTH_NODE]['ros__parameters']['nodes']['expected']
    assert '/sim_robot_node' in expected
    assert '/fastlio_mapping_node' not in expected


@pytest.fixture
def product_file(packages, monkeypatch):
    """Serve config/bringup.yaml of the stub product from data written by the test."""
    path = packages / 'bringup.yaml'
    served = launch_utils.share

    def share(package, *parts):
        if package == PRODUCT and parts == ('config', 'bringup.yaml'):
            return str(path)
        return served(package, *parts)

    monkeypatch.setattr(launch_utils, 'share', share)
    return lambda data: path.write_text(yaml.safe_dump(data))


def test_product_file_sets_the_namespace(product_file):
    product_file({'robot_ns': 'acme', 'log_level': 'debug', 'sim': {'site': 'hall'}})
    robot_args = declared(product_launch.robot(PRODUCT))
    assert (robot_args['robot_ns'], robot_args['log_level']) == ('acme', 'debug')
    assert robot_args['site'] == ''
    sim_args = declared(product_launch.sim(PRODUCT))
    assert (sim_args['robot_ns'], sim_args['site']) == ('acme', 'hall')
    assert '/acme/battery:0.5:0' in health_topics(robot())
    assert declared(product_launch.robot(PRODUCT, robot_ns='kw'))['robot_ns'] == 'kw'


def test_unknown_key_stops_the_launch(product_file):
    product_file({'robot_nss': 'acme'})
    with pytest.raises(bringup.BringupError, match=r'bringup\.yaml.*robot_nss'):
        product_launch.robot(PRODUCT)
    product_file({'sim': {'odometry': 'fast_lio'}})
    with pytest.raises(bringup.BringupError, match=r'bringup\.yaml.*sim.*odometry'):
        product_launch.sim(PRODUCT)
    product_file({'fiducials': 'yes'})
    with pytest.raises(bringup.BringupError, match=r'bringup\.yaml.*fiducials'):
        product_launch.robot(PRODUCT)


def test_set_environment_wins_over_the_file(product_file, monkeypatch):
    product_file({'robot_ns': 'acme', 'odometry': 'leg_kilo'})
    monkeypatch.setenv('ROBOT_NS', 'r2')
    robot_args = declared(product_launch.robot(PRODUCT))
    assert (robot_args['robot_ns'], robot_args['odometry']) == ('r2', 'leg_kilo')
    assert declared(product_launch.sim(PRODUCT))['robot_ns'] == 'acme'


def test_the_simulator_keeps_its_own_site(product_file):
    product_file({'site': 'lobby', 'sites_dir': '~/dharma/map', 'fiducials': True})
    robot_args = declared(product_launch.robot(PRODUCT))
    assert (robot_args['site'], robot_args['sites_dir']) == ('lobby', '~/dharma/map')
    sim_args, simulator = declared(product_launch.sim(PRODUCT)), product_launch.sim_defaults()
    assert all(sim_args[n] == simulator[n] for n in ('site', 'sites_dir', 'fiducials'))


def test_empty_environment_keeps_the_file_value(product_file, monkeypatch):
    product_file({'robot_driver': 'acme_driver', 'site': 'lobby'})
    monkeypatch.setenv('ROBOT_DRIVER', '')
    monkeypatch.setenv('SITE', '')
    robot_args = declared(product_launch.robot(PRODUCT))
    assert (robot_args['robot_driver'], robot_args['site']) == ('acme_driver', 'lobby')


def test_command_line_wins(product_file, monkeypatch):
    product_file({'robot_ns': 'acme', 'sim': {'robot_ns': 'sim_acme'}})
    monkeypatch.setenv('ROBOT_NS', 'r2')
    assert '/cli/battery:0.5:0' in health_topics(robot(robot_ns='cli'))
    assert '/cli/battery:0.5:0' in health_topics(sim(robot_ns='cli'))
    assert '/sim_acme/battery:0.5:0' in health_topics(sim())


def include_arguments(actions) -> dict:
    """Return package -> the launch arguments of its include."""
    out = {}
    for group in (a for a in actions if isinstance(a, GroupAction)):
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                args = {text(k): text(v) for k, v in sub.launch_arguments}
                out[Path(source.location).parent.parent.name] = args
    return out


def test_one_sites_dir_for_localization_mapping_navigation_and_sim(packages):
    from dharma_sim.utils.files import SITES_DIR

    readers = ('dharma_localization', 'dharma_mapping', 'dharma_navigation')
    args = include_arguments(robot(sites_dir='/s'))
    assert [args[p].get('sites_dir') for p in readers] == ['/s'] * 3
    args = include_arguments(sim(sites_dir='/s'))
    assert [args[p].get('sites_dir') for p in ('dharma_sim', *readers)] == ['/s'] * 4
    assert 'path_loader_node' not in merged_parameters(robot(sites_dir='/s'))
    assert declared(product_launch.sim(PRODUCT))['sites_dir'] == SITES_DIR
    args = include_arguments(sim())
    assert [args[p].get('sites_dir') for p in ('dharma_sim', *readers)] == [SITES_DIR] * 4


def health_topics(actions) -> list:
    """Return the health monitor's sensors.topics of the merged parameter file."""
    return merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']['sensors']['topics']


def test_health_watches_the_battery_of_robot_ns(packages):
    for name, launch in (('robot', robot), ('sim', sim)):
        topics = health_topics(launch(robot_ns='foo'))
        assert '/foo/battery:0.5:0' in topics, name
        assert not [t for t in topics if t.startswith('/robot/battery')], name


def test_a_listed_battery_entry_is_kept(packages, tmp_path):
    extra = tmp_path / 'site.yaml'
    topics = ['/livox/lidar:5.0', '/robot/battery:0.2:0']
    params = {'sensors': {'topics': topics}}
    extra.write_text(yaml.safe_dump({stack.HEALTH_NODE: {'ros__parameters': params}}))
    assert health_topics(robot(params_file=str(extra))) == topics


def test_a_stack_file_without_sensor_topics_keeps_the_health_defaults(packages, monkeypatch):
    stack_yaml = packages / 'stack.yaml'
    data = yaml.safe_load((PRODUCT_ROOT / 'config' / 'stack.yaml').read_text())
    del data[stack.HEALTH_NODE]['ros__parameters']['sensors']
    stack_yaml.write_text(yaml.safe_dump(data))
    served = launch_utils.share

    def share(package, *path):
        if package == PRODUCT and path == ('config', 'stack.yaml'):
            return str(stack_yaml)
        return served(package, *path)

    monkeypatch.setattr(launch_utils, 'share', share)
    assert health_topics(robot()) == [*HEALTH['sensors']['topics'], '/robot/battery:0.5:0']


def test_docking_false_reaches_navigation_and_health(packages):
    actions = robot(docking='false')
    assert include_arguments(actions)['dharma_navigation']['docking'] == 'false'
    expected = merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']['nodes']
    assert '/docking_node' not in expected['expected']
