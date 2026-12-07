"""The robot file: profile, sensors, odometry, driver and its bringup section (no ROS)."""

from __future__ import annotations

from pathlib import Path
import re

import pytest
import yaml

from dharma_bringup import bringup

BringupError = bringup.BringupError
CONFIG = Path(__file__).resolve().parents[1] / 'product' / 'config'
DATA = Path(__file__).resolve().parent / 'data'


def robot_file(tmp_path, robot: dict, **sections) -> str:
    path = tmp_path / 'robot.yaml'
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'robot': robot}}, **sections}))
    return str(path)


def product_robot() -> dict:
    return bringup.load_params(str(CONFIG / 'robot.yaml'))['/**']['ros__parameters']['robot']


def one_lidar(**odometry) -> dict:
    lidar = {'main': {'topic': '/points', 'frame': 'lidar'}}
    return {
        **product_robot(),
        'sensors': {'lidars': ['main'], 'lidar': lidar},
        'odometry': odometry,
    }


def test_namespace():
    assert bringup.resolve_namespace('', '') == ''  # the robot file's: none
    assert bringup.resolve_namespace(' ', 'fleet/r1') == 'fleet/r1'
    assert bringup.resolve_namespace('/robot/', '') == 'robot'  # the argument wins
    assert bringup.resolve_namespace('fleet/r1', 'robot') == 'fleet/r1'
    with pytest.raises(BringupError, match=r'robot\.driver\.namespace'):
        bringup.resolve_namespace('', 'r-1')
    for bad in ('1robot', 'ro bot', 'a//b', 'r-1'):
        with pytest.raises(BringupError, match='robot_ns'):
            bringup.resolve_namespace(bad, 'robot')


def test_odometry():
    assert bringup.resolve_odometry('', 'fast_lio') == 'fast_lio'  # robot.odometry.method
    assert bringup.resolve_odometry('', '') == 'external'  # the robot file starts no estimator
    assert bringup.resolve_odometry('', None) == 'fast_lio'  # no method in the file: as before
    assert bringup.resolve_odometry(' Fast_LIO ', '') == 'fast_lio'  # the argument wins
    with pytest.raises(BringupError, match='odometry:='):
        bringup.resolve_odometry('slam', '')
    with pytest.raises(BringupError, match=r'robot\.odometry\.method'):
        bringup.resolve_odometry('', 'slam')
    assert bringup.described_method(str(CONFIG / 'robot.yaml')) == 'fast_lio'
    assert bringup.described_method(str(DATA / 'ouster1.yaml')) == ''


def test_odometry_takes_any_registered_method(monkeypatch):
    """The methods are dharma_odometry's registry: a package that registers one adds it here."""
    from dharma_odometry import methods as registry

    registered = registry.discover()
    assert {'external', 'fast_lio'} <= set(bringup.odometry_methods())
    with pytest.raises(BringupError, match=r'registered methods: .*external.*fast_lio'):
        bringup.resolve_odometry('kiss_icp', '')
    plugin = registry.Method('kiss_icp', '', 'kiss_icp_methods', '/share')
    monkeypatch.setattr(registry, 'discover', lambda: {**registered, 'kiss_icp': plugin})
    assert bringup.resolve_odometry('KISS_ICP', '') == 'kiss_icp'
    assert bringup.resolve_odometry('', 'kiss_icp') == 'kiss_icp'


def test_a_broken_method_registry_stops_the_launch(monkeypatch):
    from dharma_odometry import methods as registry

    def broken():
        raise registry.MethodError('odometry method x (/x.yaml): unknown keys y')

    monkeypatch.setattr(registry, 'discover', broken)
    with pytest.raises(registry.MethodError, match='unknown keys y'):
        bringup.resolve_odometry('fast_lio', '')


@pytest.mark.parametrize(('value', 'described'), [('leg_kilo', ''), ('', 'leg_kilo')])
def test_leg_kilo_was_dropped(value, described):
    # Owner decision 'drop Leg-KILO': the launch names it instead of listing the methods.
    with pytest.raises(BringupError, match=r'Leg-KILO was dropped: .*external'):
        bringup.resolve_odometry(value, described)


def test_the_product_describes_one_lidar_and_its_estimator():
    profile, sensors = bringup.robot_description(str(CONFIG / 'robot.yaml'))
    assert [name for name, _ in sensors.lidars] == ['main']
    assert sensors.lidar('main').topic == '/livox/lidar'
    assert [name for name, _ in sensors.imus] == ['main']
    assert (profile.odometry.method, profile.odometry.lidars) == ('fast_lio', ('main',))
    assert profile.driver.topic('cmd_vel') == '/robot/cmd_vel'


def test_robot_description_errors(tmp_path):
    unlisted = one_lidar()
    unlisted['sensors']['lidar']['rear'] = {'topic': '/b', 'frame': 'rear'}
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidar\.rear\.topic'):
        bringup.robot_description(robot_file(tmp_path, unlisted))
    typo = one_lidar()
    typo['sensors']['lidar']['main']['rate'] = 10.0
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidar\.main\.rate'):
        bringup.robot_description(robot_file(tmp_path, typo))
    with pytest.raises(BringupError, match="'rear'"):
        bringup.robot_description(robot_file(tmp_path, one_lidar(lidars=['rear'])))
    missing = one_lidar()
    del missing['sensors']['lidar']['main']['frame']
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidar\.main\.frame'):
        bringup.robot_description(robot_file(tmp_path, missing))


def test_a_robot_file_describes_one_lidar(tmp_path):
    # The stack reads one LiDAR topic: merging several is the robot's or vendor's job.
    two = one_lidar(lidars=['main'])
    two['sensors']['lidars'] = ['main', 'rear']
    two['sensors']['lidar']['rear'] = {'topic': '/rear/points', 'frame': 'rear'}
    with pytest.raises(BringupError, match=r'robot\.sensors\.lidars \[main, rear\].*merge'):
        bringup.robot_description(robot_file(tmp_path, two))


def test_robot_file_holds_only_the_shared_and_bringup_sections(tmp_path):
    path = robot_file(tmp_path, one_lidar(), bringup={'ros__parameters': {}})
    assert bringup.robot_description(path)[1].lidar('main').frame == 'lidar'
    planner = {'ros__parameters': {'x': 1}}
    with pytest.raises(BringupError, match='planner_node'):
        bringup.robot_description(robot_file(tmp_path, one_lidar(), planner_node=planner))


def test_an_unknown_parameter_of_the_bringup_section_stops_the_launch(tmp_path):
    path = robot_file(tmp_path, one_lidar(), bringup={'ros__parameters': {'drivers': ['a']}})
    with pytest.raises(BringupError, match=r'unknown parameter bringup\.drivers'):
        bringup.robot_description(path)


@pytest.mark.parametrize('value', ['my_robot_description/urdf/my_robot.urdf', ''])
def test_a_urdf_in_the_bringup_section_stops_the_launch(tmp_path, value):
    # Owner decision 'One LiDAR input': the robot or its vendor publishes the robot model.
    path = robot_file(tmp_path, one_lidar(), bringup={'ros__parameters': {'urdf': value}})
    with pytest.raises(BringupError, match=r'bringup\.urdf was dropped: .*robot model.*remove'):
        bringup.robot_description(path)


@pytest.mark.parametrize('key', ['launch', 'run'])
@pytest.mark.parametrize('value', [['my_base_driver/bringup.launch.py'], [''], []])
def test_the_vendor_starts_its_packages_itself(tmp_path, key, value):
    # Owner decision 'Vendor packages': the stack only consumes the vendor's topics.
    path = robot_file(tmp_path, one_lidar(), bringup={'ros__parameters': {key: value}})
    named = rf'bringup\.{key} was dropped: the vendor starts its packages .*itself.*remove'
    with pytest.raises(BringupError, match=named):
        bringup.robot_description(path)


NS = 'the robot file says robot.driver.namespace "{}", the launch uses robot_ns:={}'
ODOM = 'the robot file says robot.odometry.method "{}", the launch uses odometry:={}'


@pytest.mark.parametrize(
    ('name', 'robot_ns', 'odometry', 'expected'),
    [
        ('airy2', 'robot', 'fast_lio', []),
        ('livox3', 'robot', 'fast_lio', [NS.format('', 'robot')]),
        ('livox3', '', 'fast_lio', []),
        ('ouster1', 'robot', 'fast_lio', [ODOM.format('', 'fast_lio')]),
        ('ouster1', 'robot', 'external', []),  # empty: the bringup starts no estimator
        (
            'airy2',
            'fleet/r1',
            'external',
            [NS.format('robot', 'fleet/r1'), ODOM.format('fast_lio', 'external')],
        ),
        ('ouster1', 'robot', None, []),  # sim: the simulator is the odometry
    ],
)
def test_description_conflicts_with_the_launch(name, robot_ns, odometry, expected):
    profile, _ = bringup.robot_description(str(DATA / f'{name}.yaml'))
    assert bringup.description_conflicts(profile, robot_ns, odometry) == expected


# name -> (lidars, adapter, frame policy, estimator, driver namespace, cmd_vel, command type)
EXAMPLES = {
    'airy2': (['merged'], 'pointcloud2', 'check', 'fast_lio', 'robot', '/robot/cmd_vel', 'twist'),
    'livox3': (
        ['merged'],
        'livox_custom',
        'override',
        'fast_lio',
        '',
        '/cmd_vel',
        'twist_stamped',
    ),
    'ouster1': (['main'], 'pointcloud2', 'check', '', 'robot', '/robot/cmd_vel', 'twist'),
}


@pytest.mark.parametrize('name', sorted(EXAMPLES))
def test_example_robots_are_read_as_written(name):
    lidars, adapter, policy, method, namespace, cmd_vel, cmd_type = EXAMPLES[name]
    profile, sensors = bringup.robot_description(str(DATA / f'{name}.yaml'))
    assert profile.name == name
    assert [n for n, _ in sensors.lidars] == lidars
    assert {(lidar.type, lidar.frame_policy) for _, lidar in sensors.lidars} == {(adapter, policy)}
    assert profile.odometry.method == method
    assert profile.odometry.lidars == (lidars[0],)
    assert profile.odometry.imu == next(n for n, _ in sensors.imus)
    assert profile.driver.namespace == namespace
    assert profile.driver.topic('cmd_vel') == cmd_vel
    assert profile.driver.cmd_vel_type == cmd_type


def test_example_robots_write_what_the_estimator_publishes_only_without_a_preset():
    ouster, _ = bringup.robot_description(str(DATA / 'ouster1.yaml'))
    assert (ouster.odometry.topic, ouster.odometry.urdf_frame) == ('/lio/odometry', 'os_imu')
    livox, _ = bringup.robot_description(str(DATA / 'livox3.yaml'))
    assert (livox.driver.topic('odom'), livox.driver.topic('battery')) == ('/wheel/odom', '')


def test_the_livox_example_reads_topics_that_are_published():
    # livox_ros_driver2 does not merge: multi_topic:=0 puts every sensor's scan and IMU on one
    # shared topic, multi_topic:=1 gives each its own livox/lidar_<ip> and livox/imu_<ip>. The
    # vendor starts the driver and the merge node outside the stack.
    _, sensors = bringup.robot_description(str(DATA / 'livox3.yaml'))
    for _, imu in sensors.imus:
        assert re.fullmatch(r'/livox/imu_\d+_\d+_\d+_\d+', imu.topic), imu.topic
