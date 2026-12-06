"""The robot file's description: the template and the example robots (no ROS)."""

from __future__ import annotations

from pathlib import Path
import re

import pytest

from robot_bringup import bringup

DATA = Path(__file__).resolve().parent / 'data'


def test_shipped_robot_file_describes_one_lidar(template_robot):
    profile, sensors = bringup.robot_description(template_robot)
    assert [name for name, _ in sensors.lidars] == ['main']
    assert sensors.lidar('main').topic == '/livox/lidar'
    assert [name for name, _ in sensors.imus] == ['main']
    assert profile.odometry.lidars == ('main',)
    assert profile.odometry.imu == 'main'
    assert profile.odometry.method == 'fast_lio'


# name -> (lidars, adapter, frame policy, estimator, driver namespace, cmd_vel, command type)
EXAMPLES = {
    'airy2': (
        ['merged'],
        'pointcloud2',
        'check',
        'fast_lio',
        'robot',
        '/robot/cmd_vel',
        'twist',
    ),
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
    # shared topic, multi_topic:=1 gives each its own livox/lidar_<ip> and livox/imu_<ip>.
    data = bringup.load_params(str(DATA / 'livox3.yaml'))
    run = data['bringup']['ros__parameters']['run']
    driver = next(line for line in run if line.startswith('livox_ros_driver2 '))
    assert '-p multi_topic:=1' in driver
    _, sensors = bringup.robot_description(str(DATA / 'livox3.yaml'))
    for _, imu in sensors.imus:
        assert re.fullmatch(r'/livox/imu_\d+_\d+_\d+_\d+', imu.topic), imu.topic
    for _, lidar in sensors.lidars:  # the robot's merge node publishes the one cloud
        assert any(f'output:={lidar.topic}' in line for line in run if line != driver), lidar
