"""Topics and frames of the simulated robot: from the robot description, else the sim's own."""

from __future__ import annotations

from dataclasses import replace

import pytest

from dharma_sim.core.config import SimConfig
from dharma_sim.core.interfaces import interfaces
from dharma_utils.config import ConfigError
from dharma_utils.robot import RobotProfile
from dharma_utils.robot.profile import Driver, OdometrySource, SensorNames
from dharma_utils.robot.sensors import Imu, Sensors

AIRY_IMU = Imu(topic='/airy/imu', frame='airy_imu_frame')


def described(robot: RobotProfile, **odometry) -> tuple[RobotProfile, Sensors]:
    """Return the robot with two IMUs and the odometry fields given."""
    names = SensorNames(imus=('front', 'rear'))
    imus = (('front', AIRY_IMU), ('rear', Imu(topic='/rear/imu', frame='rear_imu')))
    profile = replace(robot, sensors=names, odometry=OdometrySource(**odometry))
    return profile, Sensors(imus=imus)


def test_without_a_description_the_sim_file_names_them(robot, sim_config):
    """No odometry, IMU or driver described: the names of config/sim.yaml, as before."""
    got = interfaces(replace(sim_config, robot_ns='robot'), robot, Sensors(), driver_given=False)
    assert (got.lio_topic, got.cloud_topic) == ('Odometry', 'cloud_registered_body')
    assert (got.world_frame, got.body_frame) == ('camera_init', 'body')
    assert (got.imu_topic, got.imu_frame) == ('livox/imu', 'livox_imu_frame')
    assert (got.cmd_vel, got.odom, got.battery) == (
        '/robot/cmd_vel',
        '/robot/odom',
        '/robot/battery',
    )
    assert got.cmd_vel_type == 'twist'


def test_empty_robot_ns_keeps_relative_driver_topics(robot, sim_config):
    """The sim's own robot_ns, empty: relative names, as before."""
    got = interfaces(replace(sim_config, robot_ns=''), robot, Sensors(), driver_given=False)
    assert (got.cmd_vel, got.odom, got.battery) == ('cmd_vel', 'odom', 'battery')


def test_estimator_outputs_come_from_robot_odometry(robot, sim_config):
    """robot.odometry topic, cloud_topic, world_frame and body_frame name the LIO outputs."""
    profile, sensors = described(
        robot,
        topic='/lio/odom',
        cloud_topic='/lio/cloud',
        world_frame='lio_world',
        body_frame='lio_body',
    )
    got = interfaces(sim_config, profile, sensors, driver_given=False)
    assert (got.lio_topic, got.cloud_topic) == ('/lio/odom', '/lio/cloud')
    assert (got.world_frame, got.body_frame) == ('lio_world', 'lio_body')


def test_imu_is_the_one_odometry_reads(robot, sim_config):
    """robot.odometry.imu names the IMU: its topic and frame."""
    profile, sensors = described(robot, imu='rear')
    got = interfaces(sim_config, profile, sensors, driver_given=False)
    assert (got.imu_topic, got.imu_frame) == ('/rear/imu', 'rear_imu')


def test_imu_is_the_first_listed_when_odometry_names_none(robot, sim_config):
    """No robot.odometry.imu: the first of robot.sensors.imus."""
    profile, sensors = described(robot)
    got = interfaces(sim_config, profile, sensors, driver_given=False)
    assert (got.imu_topic, got.imu_frame) == ('/airy/imu', 'airy_imu_frame')


def test_imu_without_a_frame_keeps_the_sim_imu_frame(robot, sim_config):
    """A described IMU with an empty frame: the URDF frame of the simulated IMU."""
    profile = replace(robot, sensors=SensorNames(imus=('main',)))
    sensors = Sensors(imus=(('main', Imu(topic='/imu/data')),))
    got = interfaces(sim_config, profile, sensors, driver_given=False)
    assert (got.imu_topic, got.imu_frame) == ('/imu/data', 'livox_imu_frame')


def test_described_driver_replaces_an_empty_robot_ns(robot, sim_config):
    """Any robot.driver.* given and robot_ns empty: the driver's namespace, topics and type."""
    driver = Driver(
        namespace='', cmd_vel_topic='/cmd_vel', odom_topic='wheel/odom', battery_topic='',
        cmd_vel_type='twist_stamped',
    )  # fmt: skip
    got = interfaces(
        replace(sim_config, robot_ns=''), replace(robot, driver=driver), Sensors(), True
    )
    assert (got.cmd_vel, got.odom, got.battery) == ('/cmd_vel', '/wheel/odom', '')
    assert got.cmd_vel_type == 'twist_stamped'


def test_described_driver_namespace(robot, sim_config):
    """A relative driver topic is under robot.driver.namespace."""
    profile = replace(robot, driver=Driver(namespace='base'))
    got = interfaces(replace(sim_config, robot_ns=''), profile, Sensors(), driver_given=True)
    assert (got.cmd_vel, got.odom, got.battery) == ('/base/cmd_vel', '/base/odom', '/base/battery')


def test_a_set_robot_ns_wins_over_the_described_namespace(robot, sim_config):
    """robot_ns set (the hub always sets it): relative driver topics go under it."""
    driver = Driver(namespace='robot', odom_topic='/wheel/odom', cmd_vel_type='twist_stamped')
    got = interfaces(
        replace(sim_config, robot_ns='/r2'), replace(robot, driver=driver), Sensors(), True
    )
    assert (got.cmd_vel, got.odom, got.battery) == ('/r2/cmd_vel', '/wheel/odom', '/r2/battery')
    assert got.cmd_vel_type == 'twist_stamped'


def imu_in(robot: RobotProfile, sim_config: SimConfig, frame: str, **odometry):
    """Return the interfaces for one described IMU 'main' with this frame."""
    profile = replace(
        robot, sensors=SensorNames(imus=('main',)), odometry=OdometrySource(**odometry)
    )
    sensors = Sensors(imus=(('main', Imu(topic='/imu/data', frame=frame)),))
    return interfaces(sim_config, profile, sensors, driver_given=False)


def test_imu_frame_that_is_already_in_the_tree_is_not_used(robot, sim_config):
    """base_link, livox_frame or the body: a static child of livox_frame would make a TF cycle."""
    for frame, odometry in (
        ('base_link', {}),
        ('livox_frame', {}),
        ('body', {}),
        ('lio_body', {'body_frame': 'lio_body'}),
        ('lio_world', {'world_frame': 'lio_world'}),
        ('camera_color_optical_frame', {}),
        ('map', {}),
        ('odom', {}),
    ):
        got = imu_in(robot, sim_config, frame, **odometry)
        assert got.imu_topic == '/imu/data', frame
        assert got.imu_frame == 'livox_imu_frame', frame
        assert any('robot.sensors.imu.main.frame' in note for note in got.notes), frame


def test_imu_frame_of_its_own_is_used_without_a_note(robot, sim_config):
    """A frame no other part of the tree uses: the IMU's own, no note."""
    got = imu_in(robot, sim_config, 'airy_imu_frame')
    assert got.imu_frame == 'airy_imu_frame' and got.notes == ()


def test_estimator_outputs_follow_the_sim_parameters(robot, sim_config):
    """A2: no robot.odometry topic: lio_topic and lio_cloud_topic of the sim name the outputs."""
    config = replace(sim_config, lio_topic='lio/odom', lio_cloud_topic='lio/cloud')
    got = interfaces(config, robot, Sensors(), driver_given=False)
    assert (got.lio_topic, got.cloud_topic) == ('lio/odom', 'lio/cloud')


NAMES = ('lio_topic', 'lio_cloud_topic', 'lio_odom_frame', 'lio_body_frame', 'imu_topic')


def test_the_code_names_no_sensor_or_estimator():
    """A2: no Livox or FAST-LIO name is a code default; config/sim.yaml names them."""
    config = SimConfig()
    assert [getattr(config, name) for name in NAMES] == [''] * len(NAMES)
    assert (config.lidar.frame, config.lidar.imu_frame) == ('', '')


def test_a_name_neither_described_nor_set_is_refused(robot):
    """Without config/sim.yaml and without a description the node says what it misses."""
    with pytest.raises(ConfigError) as error:
        interfaces(SimConfig(), robot, Sensors(), driver_given=False)
    for name in (*NAMES, 'lidar.frame', 'lidar.imu_frame'):
        assert name in str(error.value), name


def test_described_names_need_no_sim_value(robot):
    """Every estimator name described: only the LiDAR frame comes from the simulator."""
    profile, sensors = described(
        robot, topic='/lio/odom', cloud_topic='/lio/cloud', world_frame='w', body_frame='b'
    )
    empty = SimConfig(lio_topic='', lio_cloud_topic='', lio_odom_frame='', lio_body_frame='')
    lidar = replace(empty.lidar, frame='lidar_link', imu_frame='')
    config = replace(empty, imu_topic='', lidar=lidar)
    got = interfaces(config, profile, sensors, driver_given=False)
    assert (got.imu_topic, got.imu_frame) == ('/airy/imu', 'airy_imu_frame')
    assert (got.lio_topic, got.world_frame) == ('/lio/odom', 'w')
