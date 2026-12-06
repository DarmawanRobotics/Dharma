"""Topics and frames of the simulated robot: from the robot description, else the sim's own."""

from __future__ import annotations

from dataclasses import replace

from dharma_sim.core.config import SimConfig
from dharma_sim.core.interfaces import interfaces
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


def test_without_a_description_the_defaults_are_unchanged(robot):
    """No odometry, IMU or driver described: today's topics and frames."""
    got = interfaces(SimConfig(robot_ns='robot'), robot, Sensors(), driver_given=False)
    assert (got.lio_topic, got.cloud_topic) == ('Odometry', 'cloud_registered_body')
    assert (got.world_frame, got.body_frame) == ('camera_init', 'body')
    assert (got.imu_topic, got.imu_frame) == ('livox/imu', 'livox_imu_frame')
    assert (got.cmd_vel, got.odom, got.battery) == (
        '/robot/cmd_vel',
        '/robot/odom',
        '/robot/battery',
    )
    assert got.cmd_vel_type == 'twist'


def test_empty_robot_ns_keeps_relative_driver_topics(robot):
    """The sim's own robot_ns, empty: relative names, as before."""
    got = interfaces(SimConfig(robot_ns=''), robot, Sensors(), driver_given=False)
    assert (got.cmd_vel, got.odom, got.battery) == ('cmd_vel', 'odom', 'battery')


def test_estimator_outputs_come_from_robot_odometry(robot):
    """robot.odometry topic, cloud_topic, world_frame and body_frame name the LIO outputs."""
    profile, sensors = described(
        robot,
        topic='/lio/odom',
        cloud_topic='/lio/cloud',
        world_frame='lio_world',
        body_frame='lio_body',
    )
    got = interfaces(SimConfig(), profile, sensors, driver_given=False)
    assert (got.lio_topic, got.cloud_topic) == ('/lio/odom', '/lio/cloud')
    assert (got.world_frame, got.body_frame) == ('lio_world', 'lio_body')


def test_imu_is_the_one_odometry_reads(robot):
    """robot.odometry.imu names the IMU: its topic and frame."""
    profile, sensors = described(robot, imu='rear')
    got = interfaces(SimConfig(), profile, sensors, driver_given=False)
    assert (got.imu_topic, got.imu_frame) == ('/rear/imu', 'rear_imu')


def test_imu_is_the_first_listed_when_odometry_names_none(robot):
    """No robot.odometry.imu: the first of robot.sensors.imus."""
    profile, sensors = described(robot)
    got = interfaces(SimConfig(), profile, sensors, driver_given=False)
    assert (got.imu_topic, got.imu_frame) == ('/airy/imu', 'airy_imu_frame')


def test_imu_without_a_frame_keeps_the_sim_imu_frame(robot):
    """A described IMU with an empty frame: the URDF frame of the simulated IMU."""
    profile = replace(robot, sensors=SensorNames(imus=('main',)))
    sensors = Sensors(imus=(('main', Imu(topic='/imu/data')),))
    got = interfaces(SimConfig(), profile, sensors, driver_given=False)
    assert (got.imu_topic, got.imu_frame) == ('/imu/data', 'livox_imu_frame')


def test_described_driver_replaces_an_empty_robot_ns(robot):
    """Any robot.driver.* given and robot_ns empty: the driver's namespace, topics and type."""
    driver = Driver(
        namespace='', cmd_vel_topic='/cmd_vel', odom_topic='wheel/odom', battery_topic='',
        cmd_vel_type='twist_stamped',
    )  # fmt: skip
    got = interfaces(SimConfig(robot_ns=''), replace(robot, driver=driver), Sensors(), True)
    assert (got.cmd_vel, got.odom, got.battery) == ('/cmd_vel', '/wheel/odom', '')
    assert got.cmd_vel_type == 'twist_stamped'


def test_described_driver_namespace(robot):
    """A relative driver topic is under robot.driver.namespace."""
    got = interfaces(SimConfig(robot_ns=''), replace(robot, driver=Driver(namespace='base')),
                     Sensors(), driver_given=True)  # fmt: skip
    assert (got.cmd_vel, got.odom, got.battery) == ('/base/cmd_vel', '/base/odom', '/base/battery')


def test_a_set_robot_ns_wins_over_the_described_namespace(robot):
    """robot_ns set (the hub always sets it): relative driver topics go under it."""
    driver = Driver(namespace='robot', odom_topic='/wheel/odom', cmd_vel_type='twist_stamped')
    got = interfaces(SimConfig(robot_ns='/r2'), replace(robot, driver=driver), Sensors(), True)
    assert (got.cmd_vel, got.odom, got.battery) == ('/r2/cmd_vel', '/wheel/odom', '/r2/battery')
    assert got.cmd_vel_type == 'twist_stamped'


def imu_in(robot: RobotProfile, frame: str, **odometry):
    """Return the interfaces for one described IMU 'main' with this frame."""
    profile = replace(
        robot, sensors=SensorNames(imus=('main',)), odometry=OdometrySource(**odometry)
    )
    sensors = Sensors(imus=(('main', Imu(topic='/imu/data', frame=frame)),))
    return interfaces(SimConfig(), profile, sensors, driver_given=False)


def test_imu_frame_that_is_already_in_the_tree_is_not_used(robot):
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
        got = imu_in(robot, frame, **odometry)
        assert got.imu_topic == '/imu/data', frame
        assert got.imu_frame == 'livox_imu_frame', frame
        assert any('robot.sensors.imu.main.frame' in note for note in got.notes), frame


def test_imu_frame_of_its_own_is_used_without_a_note(robot):
    """A frame no other part of the tree uses: the IMU's own, no note."""
    got = imu_in(robot, 'airy_imu_frame')
    assert got.imu_frame == 'airy_imu_frame' and got.notes == ()
