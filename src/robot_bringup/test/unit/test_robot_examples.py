"""The robot file's description: the template and the example robots (no ROS)."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from robot_bringup import bringup

CONFIG = Path(__file__).resolve().parents[2] / 'config'
DATA = Path(__file__).resolve().parent / 'data'
MEASURED_ROBOT = Path(__file__).resolve().parents[1] / 'measured_robot.yaml'


def write(path: Path, data) -> str:
    path.write_text(yaml.safe_dump(data))
    return str(path)


def shipped_robot() -> dict:
    """Return a robot block with every measured field (the test's example robot)."""
    data = bringup.load_params(str(MEASURED_ROBOT))
    return data['/**']['ros__parameters']['robot']


def template_measured(tmp_path) -> str:
    """Return the template's robot file with the measured fields of the test robot added."""
    data = bringup.load_params(str(CONFIG / 'robot.yaml'))
    robot = data['/**']['ros__parameters']['robot']
    measured = shipped_robot()
    for key in ('base_height', 'footprint', 'limits'):
        robot[key] = measured[key]
    return write(tmp_path / 'template.yaml', data)


def test_shipped_robot_file_describes_one_lidar(tmp_path):
    profile, sensors = bringup.robot_description(template_measured(tmp_path))
    assert [name for name, _ in sensors.lidars] == ['main']
    assert sensors.lidar('main').topic == '/livox/lidar'
    assert [name for name, _ in sensors.imus] == ['main']
    assert profile.odometry.lidars == ('main',)
    assert profile.odometry.imu == 'main'
    assert profile.odometry.method == 'fast_lio'


# name -> (lidars, adapter, frame policy, estimator, driver namespace, cmd_vel, command type)
EXAMPLES = {
    'airy2': (
        ['front', 'rear'],
        'pointcloud2',
        'check',
        'fast_lio',
        'robot',
        '/robot/cmd_vel',
        'twist',
    ),
    'livox3': (
        ['front', 'left', 'right'],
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
    assert len({lidar.topic for _, lidar in sensors.lidars}) == len(lidars)  # one topic each
    assert len({lidar.frame for _, lidar in sensors.lidars}) == len(lidars)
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
