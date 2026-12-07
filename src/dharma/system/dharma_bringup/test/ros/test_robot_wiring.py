"""The robot launch derives the package parameters from the robot file and the preset."""

from __future__ import annotations

from pathlib import Path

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
    written_parameters,
)
import yaml

from dharma_bringup import bringup, launch_utils, params, stack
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
    # Written as '/**/<node>', so a node under a pushed namespace reads its section too; Foxy's
    # rcl skips '/**/<node>', so there wait_still's section also has its root name.
    written = list(written_parameters(actions))
    wild = [k for k in written if k == '/**' or k.startswith('/**/')]
    assert len(wild) == len(set(map(params.node_name, wild))), written
    full = [] if WILDCARD_SECTIONS else ['/odometry_gate']
    assert [k for k in written if k not in wild] == full, written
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


@pytest.mark.parametrize('key', ['', '/', '/**/'])
def test_health_defaults_under_any_node_key(key):
    # dharma_health's installed defaults keyed '<node>', '/<node>' or '/**/<node>'.
    path = Path(launch_utils.share('dharma_health', 'config', 'health_params.yaml'))
    before = merged_parameters(robot())[stack.HEALTH_NODE]
    section = params.node_sections(bringup.load_params(str(path)))[stack.HEALTH_NODE]
    path.write_text(yaml.safe_dump({key + stack.HEALTH_NODE: section}))
    assert merged_parameters(robot())[stack.HEALTH_NODE] == before


@pytest.fixture
def no_preset_method(monkeypatch) -> str:
    """Return an estimator method dharma_odometry has no preset for (a sample, not a real one)."""
    monkeypatch.setattr(bringup, 'ODOMETRY_METHODS', (*bringup.ODOMETRY_METHODS, 'my_lio'))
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


def test_unwatched_odometry_is_named(template):
    # external, no robot.odometry.topic or rate_hz: health would watch no odometry in silence
    lines = notes(robot(robot_params=template, odometry='external'))
    assert any(n.startswith('WARNING') and 'robot.odometry.rate_hz' in n for n in lines), lines


def test_an_estimator_without_a_preset_needs_its_outputs_in_the_robot_file(
    template, no_preset_method
):
    gap = r'presets/my_lio\.yaml.*robot\.odometry\.topic, world_frame, body_frame'
    with pytest.raises(bringup.BringupError, match=gap):
        robot(robot_params=template, odometry=no_preset_method)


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
    # dharma_sim is described by its own parameters (config/sim.yaml of the product).
    values = health(sim())
    assert 'tf' not in values
    assert 'degradation' not in values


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


def gate_files(arguments: dict) -> list:
    """Return the files wait_still reads, as dharma_odometry's launch hands them to it."""
    defaults = Path(real_share('dharma_odometry'), 'config', 'odometry_params.yaml')
    names = ('robot_params', 'params_file', 'site_config')
    return [dl.defaults_file(str(defaults)), *(arguments[n] for n in names if arguments.get(n))]


def test_the_odometry_gate_reads_the_robot_files_imu_as_wait_still_starts_it(template):
    # wait_still runs at the root on every distro and takes the files without a per-node copy.
    # The IMU topic is one no package default uses, so the gate can only read it from the file.
    data = bringup.load_params(template)
    data['/**']['ros__parameters']['robot']['sensors']['imu']['main']['topic'] = '/test/imu'
    arguments = include_arguments(
        robot(robot_params=write(Path(template), data)), 'dharma_odometry'
    )
    assert arguments['params_file'] == arguments['site_config']
    files = gate_files(arguments)
    assert '/test/imu' not in Path(files[0]).read_text()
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


@pytest.mark.parametrize('wildcards', [True, False])
def test_the_gate_section_gets_its_root_name_from_dharma_utils_on_foxy(
    template, monkeypatch, wildcards
):
    # The merged file reaches wait_still unchanged: on Foxy, dl.defaults_file names the gate's
    # section for the root; every other node gets its per-node copy from dl.parameters.
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', wildcards)
    written = written_parameters(robot(robot_params=template))
    full = [k for k in written if not k.startswith('/**')]
    assert full == ([] if wildcards else ['/odometry_gate']), list(written)
    gate = written['/**/odometry_gate']
    assert gate['ros__parameters']['imu_topic'] == '/livox/imu'
    assert all(written[k] == gate for k in full)
