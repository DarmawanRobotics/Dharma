from __future__ import annotations

import pytest

from dharma_utils.config import ConfigError, build, entries
from dharma_utils.robot import Driver, RobotProfile
from dharma_utils.robot.sensors import Imu, Lidar, known_names, read

NEW_SECTIONS = ('sensors', 'odometry', 'driver')
TWO = {
    'robot.sensors.lidars': ['front', 'rear'],
    'robot.sensors.lidar.front.topic': '/a',
    'robot.sensors.lidar.front.frame': 'lidar_front',
    'robot.sensors.lidar.rear.topic': '/b',
    'robot.sensors.lidar.rear.frame': 'lidar_rear',
    'robot.sensors.lidar.rear.required': False,
}


def problems_of(call) -> str:
    with pytest.raises(ConfigError) as error:
        call()
    return '; '.join(error.value.problems)


def test_two_lidars_are_read_in_order():
    sensors = read(TWO)
    assert [name for name, _ in sensors.lidars] == ['front', 'rear']
    assert sensors.lidar('front').type == 'pointcloud2'
    assert sensors.lidar('front').required is True
    assert sensors.lidar('rear').required is False
    assert sensors.imus == ()


def test_an_imu_is_read_with_its_defaults():
    values = {
        'robot.sensors.imus': ['main'],
        'robot.sensors.imu.main.topic': '/livox/imu',
        'robot.sensors.imu.main.frame': 'livox_imu_frame',
    }
    sensors = read(values)
    assert sensors.imu('main') == Imu(topic='/livox/imu', frame='livox_imu_frame', rate_hz=0.0)


def test_a_profile_without_description_is_still_valid():
    robot = build(RobotProfile, {}, 'robot.')
    assert robot.sensors.lidars == () and robot.sensors.imus == ()
    assert robot.odometry.mode == 'bridge' and robot.odometry.method == ''
    assert robot.driver.namespace == 'robot' and robot.driver.cmd_vel_type == 'twist'
    assert read({}).lidars == ()


def test_an_empty_string_list_is_no_lidar():
    assert read({'robot.sensors.lidars': ['']}).lidars == ()
    assert build(RobotProfile, {'robot.sensors.lidars': ['']}, 'robot.').sensors.lidars == ()


@pytest.mark.parametrize(
    ('extra', 'named'),
    [
        ({'robot.sensors.lidar.side.topic': '/c'}, 'robot.sensors.lidar.side.topic'),
        ({'robot.sensors.lidar.front.topik': '/c'}, 'robot.sensors.lidar.front.topik'),
        ({'robot.sensors.imu.main.topic': '/i'}, 'robot.sensors.imu.main.topic'),
        ({'robot.sensors.lidar.front.topic': ''}, 'robot.sensors.lidar.front.topic'),
        ({'robot.sensors.lidar.rear.frame': ''}, 'robot.sensors.lidar.rear.frame'),
        ({'robot.sensors.lidar.rear.stamp': 'late'}, 'robot.sensors.lidar.rear.stamp'),
    ],
)
def test_a_wrong_section_or_field_names_the_parameter(extra, named):
    assert named in problems_of(lambda: read({**TWO, **extra}))


@pytest.mark.parametrize('name', ['Front', '2nd', 'on', 'no', 'a-b'])
def test_a_bad_sensor_name_names_the_list(name):
    values = {'robot.sensors.lidars': [name]}
    assert 'robot.sensors.lidars' in problems_of(lambda: build(RobotProfile, values, 'robot.'))
    assert 'robot.sensors.lidars' in problems_of(lambda: read(values))


def test_a_duplicate_name_is_refused():
    values = {'robot.sensors.imus': ['main', 'main']}
    assert 'robot.sensors.imus' in problems_of(lambda: build(RobotProfile, values, 'robot.'))


@pytest.mark.parametrize(
    ('values', 'named'),
    [
        ({'robot.odometry.lidars': ['front', 'side']}, 'robot.odometry.lidars'),
        ({'robot.odometry.imu': 'main'}, 'robot.odometry.imu'),
    ],
)
def test_odometry_names_only_described_sensors(values, named):
    profile = {'robot.sensors.lidars': ['front', 'rear'], **values}
    assert named in problems_of(lambda: build(RobotProfile, profile, 'robot.'))


def test_odometry_on_a_described_lidar_and_imu():
    profile = {
        'robot.sensors.lidars': ['front'],
        'robot.sensors.imus': ['front'],
        'robot.odometry.method': 'fast_lio',
        'robot.odometry.lidars': ['front'],
        'robot.odometry.imu': 'front',
    }
    robot = build(RobotProfile, profile, 'robot.')
    assert robot.odometry.lidars == ('front',) and robot.odometry.imu == 'front'


def test_driver_topics_resolve_under_the_namespace():
    assert Driver.resolve('robot', 'cmd_vel') == '/robot/cmd_vel'
    assert Driver.resolve('/robot/', 'cmd_vel') == '/robot/cmd_vel'
    assert Driver.resolve('', 'cmd_vel') == '/cmd_vel'
    assert Driver.resolve('robot', '/x') == '/x'
    assert Driver.resolve('robot', '') == ''
    assert Driver().topic('battery') == '/robot/battery'


def test_known_names_hold_the_profile_and_the_listed_sections():
    names = known_names(TWO)
    assert 'robot.limits.max_vx' in names and 'robot.driver.cmd_vel_type' in names
    assert 'robot.sensors.lidar.rear.lowest_beam_deg' in names
    assert not any(n.startswith('robot.sensors.imu.') for n in names)


def test_every_description_entry_is_read_only():
    new = [e for e in entries(RobotProfile, 'robot.') if e.name.split('.')[1] in NEW_SECTIONS]
    assert len(new) == 18
    assert all(e.spec.live is False for e in new)
    assert all(e.spec.live is False for e in entries(Lidar) + entries(Imu))
