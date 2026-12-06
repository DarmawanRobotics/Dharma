"""Topics and frames of the simulated robot: from the robot description, else the sim's own."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_sim.core.config import SimConfig
from dharma_utils.robot import RobotProfile
from dharma_utils.robot.sensors import Imu, Sensors

LIO_ODOMETRY_TOPIC = 'Odometry'  # FAST-LIO's outputs, relative: /<namespace>/Odometry
LIO_CLOUD_TOPIC = 'cloud_registered_body'


@dataclass(frozen=True)
class Interfaces:
    """Where the simulator publishes and listens; an empty driver topic: not used."""

    lio_topic: str
    cloud_topic: str
    world_frame: str
    body_frame: str
    imu_topic: str
    imu_frame: str
    cmd_vel: str
    odom: str
    battery: str
    cmd_vel_type: str


def described_imu(robot: RobotProfile, sensors: Sensors) -> Imu | None:
    """Return the IMU robot.odometry.imu names, else the first listed one, else None."""
    if robot.odometry.imu:
        return sensors.imu(robot.odometry.imu)
    return sensors.imus[0][1] if sensors.imus else None


def interfaces(
    cfg: SimConfig, robot: RobotProfile, sensors: Sensors, driver_given: bool
) -> Interfaces:
    """Return the topics and frames: each described value wins over the sim's own parameter."""
    odometry = robot.odometry
    imu = described_imu(robot, sensors)
    ns = cfg.robot_ns.strip('/')
    if driver_given:  # any robot.driver.* set: its topics and type; a set robot_ns still wins
        driver = robot.driver
        namespace = ns or driver.namespace  # the hub passes robot_ns and drives /<robot_ns>
        cmd_vel, odom, battery = (
            driver.resolve(namespace, getattr(driver, f'{n}_topic'))
            for n in ('cmd_vel', 'odom', 'battery')
        )
        cmd_vel_type = driver.cmd_vel_type
    else:
        cmd_vel, odom, battery = (
            f'/{ns}/{n}' if ns else n for n in ('cmd_vel', 'odom', 'battery')
        )
        cmd_vel_type = 'twist'
    return Interfaces(
        lio_topic=odometry.topic or LIO_ODOMETRY_TOPIC,
        cloud_topic=odometry.cloud_topic or LIO_CLOUD_TOPIC,
        world_frame=odometry.world_frame or cfg.lio_odom_frame,
        body_frame=odometry.body_frame or cfg.lio_body_frame,
        imu_topic=imu.topic if imu else cfg.imu_topic,
        imu_frame=(imu.frame if imu else '') or cfg.lidar.imu_frame,
        cmd_vel=cmd_vel,
        odom=odom,
        battery=battery,
        cmd_vel_type=cmd_vel_type,
    )
