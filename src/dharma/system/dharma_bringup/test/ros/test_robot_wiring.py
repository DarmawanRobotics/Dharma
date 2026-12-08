"""The robot launch derives the package parameters from the robot file and the preset."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext
import pytest
import rclpy
from wiring_helpers import (
    DATA,
    ROBOT,
    health,
    include_arguments,
    merged_parameters,
    notes,
    real_share,
    robot,
    serve,
    sim,
    text,
    written_parameters,
)
import yaml

from dharma_bringup import bringup, launch_utils, params, stack
from dharma_odometry import methods as registry
from dharma_utils.ros import launch as dl
from dharma_utils.ros.launch import WILDCARD_SECTIONS

OUTPUTS = ('mode', 'topic', 'rate_hz', 'world_frame', 'body_frame', 'cloud_topic')


@pytest.fixture(autouse=True)
def packages(tmp_path, monkeypatch):
    """Serve the stub product, stub launches, the installed presets and health defaults."""
    for variable, _, _ in launch_utils.ARGUMENTS.values():
        if variable:
            monkeypatch.delenv(variable, raising=False)
    monkeypatch.setattr(launch_utils, 'share', serve(tmp_path))
    return tmp_path


def write(path: Path, data: dict) -> str:
    path.write_text(yaml.safe_dump(data))
    return str(path)


@pytest.fixture
def template(tmp_path) -> str:
    """Return the product's robot file as the template ships it: the preset's outputs unset."""
    data = bringup.load_params(str(ROBOT))
    odometry = data['/**']['ros__parameters']['robot']['odometry']
    for key in OUTPUTS:
        del odometry[key]
    return write(tmp_path / 'template.yaml', data)


def test_robot_launch_wires_the_estimator_preset(template):
    actions = robot(robot_params=template)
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
    # Written as '/**/<node>', so a node under a pushed namespace reads its section too (on Foxy
    # through the per-node copies of each package launch).
    written = list(written_parameters(actions))
    wild = [k for k in written if k == '/**' or k.startswith('/**/')]
    assert len(wild) == len(set(map(params.node_name, wild))), written
    assert [k for k in written if k not in wild] == [], written
    assert not [n for n in notes(actions) if 'no node is called' in n], notes(actions)
    arguments = include_arguments(actions, 'dharma_odometry')
    described = bringup.load_params(arguments['robot_params'])['/**']['ros__parameters']
    assert described['robot']['odometry']['topic'] == '/Odometry'  # the preset's, for every node
    assert 'wait_still' not in arguments
    lidar = data['lidar_sector_node']['ros__parameters']['input']
    assert (lidar['type'], lidar['livox_topic'], lidar['frame']) == (
        'livox_custom',
        '/livox/lidar',
        'livox_frame',
    )


def test_health_follows_the_robot_file():
    actions = robot(robot_params=str(DATA / 'ouster1.yaml'), odometry='external')
    values = health(actions)
    assert values['sensors']['topics'] == [
        '/ouster/points:5.0',
        '/lio/odometry:8.0',
        '/robot/battery:0.5:0',
    ]
    assert values['degradation']['rules'] == [
        'tf:*=0.5',
        'sensor:/ouster/points=0.5',
        'sensor:/lio/odometry=0.5',
    ]
    assert values['tf']['edges'] == ['lio_init->lio_body']
    assert values['sensors']['relays'] == ['/ouster/points=perception/cloud_preview']


@pytest.mark.parametrize('key', ['', '/', '/**/'])
def test_health_defaults_under_any_node_key(key):
    # dharma_health's installed defaults keyed '<node>', '/<node>' or '/**/<node>'.
    path = Path(launch_utils.share('dharma_health', 'config', 'health_params.yaml'))
    before = merged_parameters(robot())[stack.HEALTH_NODE]
    section = params.node_sections(bringup.load_params(str(path)))[stack.HEALTH_NODE]
    path.write_text(yaml.safe_dump({key + stack.HEALTH_NODE: section}))
    assert merged_parameters(robot())[stack.HEALTH_NODE] == before


def my_lio(**values) -> registry.Method:
    """Return a sample method without a preset (no real estimator)."""
    spec = registry.Estimator('my_lio', 'my_lio_node', 'my_lio_node', '/share/my_lio.yaml')
    return registry.Method('my_lio', '', 'my_lio', '/share', estimator=spec, **values)


def register(monkeypatch, method: registry.Method) -> None:
    """Add a method to dharma_odometry's registry, as a package's descriptor would."""
    registered = registry.discover()
    monkeypatch.setattr(registry, 'discover', lambda: {**registered, method.name: method})


@pytest.fixture
def no_preset_method(monkeypatch) -> str:
    """Return an estimator method dharma_odometry has no preset for (a sample, not a real one)."""
    register(monkeypatch, my_lio())
    return 'my_lio'


def test_the_robot_file_picks_the_estimator(no_preset_method):
    ouster = str(DATA / 'ouster1.yaml')  # method "": none started
    actions = robot(robot_params=ouster)
    assert include_arguments(actions, 'dharma_odometry')['method'] == 'external'
    assert '/fastlio_mapping_node' not in health(actions)['nodes']['expected']
    assert not [n for n in notes(actions) if 'robot.odometry.method' in n], notes(actions)
    assert include_arguments(robot(), 'dharma_odometry')['method'] == 'fast_lio'
    chosen = robot(robot_params=ouster, odometry='external')
    assert include_arguments(chosen, 'dharma_odometry')['method'] == 'external'
    chosen = robot(robot_params=ouster, odometry=no_preset_method)  # the file's outputs
    assert include_arguments(chosen, 'dharma_odometry')['method'] == no_preset_method
    lines = notes(chosen)
    assert any('robot.odometry.method ""' in n and 'odometry:=my_lio' in n for n in lines)


def test_a_file_that_sets_a_derived_key_wins_with_a_warning(tmp_path):
    extra = {'grid_mapper_node': {'ros__parameters': {'cloud_topic': '/my/cloud'}}}
    actions = robot(params_file=write(tmp_path / 'site.yaml', extra))
    assert merged_parameters(actions)['grid_mapper_node']['ros__parameters'] == {
        'cloud_topic': '/my/cloud'
    }
    lines = notes(actions)
    assert any('grid_mapper_node cloud_topic' in n and 'robot file' in n for n in lines), lines


def test_a_robot_without_an_imu_starts_the_estimator_without_the_still_gate(tmp_path):
    data = bringup.load_params(str(DATA / 'ouster1.yaml'))
    described = data['/**']['ros__parameters']['robot']
    described['sensors']['imus'] = ['']
    del described['sensors']['imu']
    described['odometry']['imu'] = ''
    actions = robot(robot_params=write(tmp_path / 'no_imu.yaml', data), odometry='external')
    assert include_arguments(actions, 'dharma_odometry')['wait_still'] == 'false'


def test_unwatched_external_odometry_stops_the_robot_launch(template):
    # external, no rate_hz or frames (the topic falls back to the driver's odom): unwatched
    gap = r'odometry external: .*outside the stack.*odometry\.world_frame, body_frame, rate_hz'
    with pytest.raises(bringup.BringupError, match=gap) as error:
        robot(robot_params=template, odometry='external')
    assert 'robot.odometry.watch: false' in str(error.value)


def test_unwatched_odometry_runs_only_when_the_robot_file_says_so(template, tmp_path):
    data = bringup.load_params(template)
    data['/**']['ros__parameters']['robot']['odometry']['watch'] = False
    lines = notes(robot(robot_params=write(tmp_path / 'opt_out.yaml', data), odometry='external'))
    opt_out = [n for n in lines if n.startswith('WARNING robot.odometry.watch is false')]
    assert len(opt_out) == 1 and ' world_frame, body_frame, rate_hz empty' in opt_out[0]
    assert 'health reports odometry:unwatched' in opt_out[0]
    assert any('health watches no odometry' in n or 'robot.odometry.rate_hz' in n for n in lines)


def test_an_empty_odometry_topic_is_the_drivers_odometry(template, tmp_path):
    data = bringup.load_params(template)
    robot_block = data['/**']['ros__parameters']['robot']
    robot_block['odometry'].update({'rate_hz': 50.0, 'world_frame': 'w', 'body_frame': 'b'})
    actions = robot(robot_params=write(tmp_path / 'driver.yaml', data), odometry='external')
    assert '/robot/odom:40.0' in health(actions)['sensors']['topics']
    robot_block['driver']['odom_topic'] = ''  # no driver odometry either: the topic is named
    with pytest.raises(bringup.BringupError, match=r'set robot\.odometry\.topic in'):
        robot(robot_params=write(tmp_path / 'none.yaml', data), odometry='external')


def test_a_robot_file_that_writes_the_external_outputs_launches(template, tmp_path):
    data = bringup.load_params(template)
    data['/**']['ros__parameters']['robot']['odometry'].update(
        {'topic': '/vendor/odom', 'rate_hz': 50.0, 'world_frame': 'w', 'body_frame': 'b'}
    )
    actions = robot(robot_params=write(tmp_path / 'filled.yaml', data), odometry='external')
    assert '/vendor/odom:40.0' in health(actions)['sensors']['topics']
    assert not [n for n in notes(actions) if 'robot.odometry.watch' in n], notes(actions)


def test_an_estimator_without_a_preset_needs_its_outputs_in_the_robot_file(
    template, no_preset_method
):
    gap = r'odometry my_lio: .*no preset.*robot\.odometry\.world_frame, body_frame, rate_hz'
    with pytest.raises(bringup.BringupError, match=gap):
        robot(robot_params=template, odometry=no_preset_method)


def test_a_registered_method_without_a_preset_writes_what_it_publishes(template, monkeypatch):
    """A method descriptor's publishes stand in for the preset's robot.odometry outputs."""
    outputs = {'topic': '/my_lio/odom', 'world_frame': 'my_init', 'body_frame': 'my_body'}
    register(monkeypatch, my_lio(publishes=outputs))
    with pytest.raises(bringup.BringupError, match=r'robot\.odometry\.rate_hz'):
        robot(robot_params=template, odometry='my_lio')  # the rate is the robot file's
    data = bringup.load_params(template)
    data['/**']['ros__parameters']['robot']['odometry']['rate_hz'] = 10.0
    rated = write(Path(template).with_name('rated.yaml'), data)
    actions = robot(robot_params=rated, odometry='my_lio')
    arguments = include_arguments(actions, 'dharma_odometry')
    assert arguments['method'] == 'my_lio'
    described = bringup.load_params(arguments['robot_params'])['/**']['ros__parameters']
    odometry = described['robot']['odometry']
    assert {k: odometry[k] for k in outputs} == outputs
    assert '/my_lio_node' in health(actions)['nodes']['expected']


def test_a_robot_without_a_lidar_stops_the_robot_launch(tmp_path):
    data = bringup.load_params(str(DATA / 'ouster1.yaml'))
    described = data['/**']['ros__parameters']['robot']
    described['sensors']['lidars'] = ['']
    del described['sensors']['lidar']
    described['odometry']['lidars'] = ['']
    with pytest.raises(bringup.BringupError, match='lists no LiDAR'):
        robot(robot_params=write(tmp_path / 'no_lidar.yaml', data))


def test_several_lidars_stop_the_launch(tmp_path):
    data = bringup.load_params(str(DATA / 'airy2.yaml'))
    sensors = data['/**']['ros__parameters']['robot']['sensors']
    sensors['lidars'] = ['merged', 'rear']
    sensors['lidar']['rear'] = {'topic': '/rear/rslidar_points', 'frame': 'rear_lidar'}
    path = write(tmp_path / 'two_lidars.yaml', data)
    for launch in (robot, sim):
        with pytest.raises(bringup.BringupError, match=r'robot\.sensors\.lidars \[merged, rear\]'):
            launch(robot_params=path)


def test_the_simulator_derives_nothing():
    # dharma_sim is described by its own parameters (config/sim.yaml of the product): health's
    # rules are the simulator's outputs (stack.sim_health), none of the robot file's LiDARs.
    values = health(sim())
    assert 'tf' not in values
    rules = values['degradation']['rules']
    assert rules == ['sensor:*/cloud_registered_body=0.5', 'sensor:*/Odometry=0.5', 'tf:*=0.5']


@pytest.mark.skipif(
    not WILDCARD_SECTIONS, reason="Foxy: dharma_utils copies '/**/<node>' per node"
)
def test_the_merged_file_reaches_a_node_in_a_namespace(template):
    path = include_arguments(robot(robot_params=template), 'dharma_health')['params_file']
    context = rclpy.Context()
    rclpy.init(args=['--ros-args', '--params-file', path], context=context)
    try:
        node = rclpy.create_node(
            'odometry_monitor_node',
            namespace='robot',
            context=context,
            automatically_declare_parameters_from_overrides=True,
        )
        try:
            assert node.get_parameter('restart.at_origin').value is True
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown(context=context)


def odometry_launch():
    """Return dharma_odometry's installed launch file as a module."""
    path = Path(real_share('dharma_odometry'), 'launch', 'odometry.launch.py')
    spec = importlib.util.spec_from_file_location('installed_odometry_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def gate_files(actions, monkeypatch, stack_ns: str = '') -> list:
    """Return the files dharma_odometry's launch hands wait_still for the bringup's include."""
    module = odometry_launch()
    handed = []
    monkeypatch.setattr(module, 'gate_prefix', lambda arg, files: handed.extend(files))
    declared = module.generate_launch_description().get_launch_arguments()
    ctx = LaunchContext()
    ctx.launch_configurations.update({a.name: text(a.default_value) for a in declared})
    ctx.launch_configurations.update(include_arguments(actions, 'dharma_odometry'))
    ctx.launch_configurations['ros_namespace'] = f'/{stack_ns}' if stack_ns else ''
    module.launch_setup(ctx)
    assert handed, 'dharma_odometry started no gate'
    return handed


def with_test_imu(template: str) -> str:
    """Return the robot file with an IMU topic no package default uses (template rewritten)."""
    data = bringup.load_params(template)
    data['/**']['ros__parameters']['robot']['sensors']['imu']['main']['topic'] = '/test/imu'
    return write(Path(template), data)


@pytest.mark.parametrize('stack_ns', ['', 'fleet/r1'])
def test_the_odometry_gate_reads_the_robot_files_imu_from_dharma_odometrys_launch(
    template, monkeypatch, stack_ns
):
    # wait_still runs at the root on every distro, also under stack_ns: the files are the ones
    # dharma_odometry's installed launch hands it (per-node copies on Foxy).
    actions = robot(robot_params=with_test_imu(template), stack_ns=stack_ns)
    files = gate_files(actions, monkeypatch, stack_ns)
    context = rclpy.Context()
    rclpy.init(
        args=['--ros-args', *(a for f in files for a in ('--params-file', f))], context=context
    )
    try:
        node = rclpy.create_node(
            'odometry_gate', context=context, automatically_declare_parameters_from_overrides=True
        )
        try:
            assert node.get_parameter('imu_topic').value == '/test/imu'
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown(context=context)


@pytest.mark.parametrize('stack_ns', ['', 'fleet/r1'])
def test_on_foxy_dharma_odometry_hands_the_gate_sections_of_the_root(
    template, monkeypatch, stack_ns
):
    # Foxy's rcl skips '/**/<node>' and matches '/**' or the full name only: dharma_odometry's
    # launch hands the gate per-node copies for /odometry_gate. The merged file keeps the
    # wildcard keys only, so nothing in it names the gate for a namespace it does not run in.
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    actions = robot(robot_params=with_test_imu(template), stack_ns=stack_ns)
    written = written_parameters(actions)
    assert [k for k in written if not k.startswith('/**')] == [], list(written)
    imu_topic = None
    for path in gate_files(actions, monkeypatch, stack_ns):
        data = bringup.load_params(path)
        assert not [k for k in data if k.startswith('/**/')], (path, list(data))
        for key in (k for k in data if k in ('/**', '/odometry_gate')):  # as Foxy's rcl reads
            imu_topic = data[key]['ros__parameters'].get('imu_topic', imu_topic)
    assert imu_topic == '/test/imu'
