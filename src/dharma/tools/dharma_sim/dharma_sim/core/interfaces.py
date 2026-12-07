"""Topics and frames of the simulated robot: from the robot description, else the sim's own."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_sim.core.config import SimConfig
from dharma_utils.config import ConfigError
from dharma_utils.robot import RobotProfile
from dharma_utils.robot.sensors import Imu, Sensors, imu_prefix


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
    notes: tuple[str, ...] = ()  # described values not used, for a warning


def described_imu(robot: RobotProfile, sensors: Sensors) -> tuple[str, Imu] | None:
    """Return (name, IMU) robot.odometry.imu names, else the first listed one, else None."""
    if robot.odometry.imu:
        return robot.odometry.imu, sensors.imu(robot.odometry.imu)
    return sensors.imus[0] if sensors.imus else None


def imu_frame(
    cfg: SimConfig, taken: set[str], described: tuple[str, Imu] | None
) -> tuple[str, tuple[str, ...]]:
    """Return (IMU frame, notes): the described frame unless the TF tree already has it."""
    name, imu = described or ('', None)
    if imu is None or not imu.frame:
        return cfg.lidar.imu_frame, ()
    if imu.frame not in taken:
        return imu.frame, ()
    # the sim sends <lidar.frame> -> IMU frame: a frame already in the tree gets a cycle or a
    # second parent (base_link, livox_frame, the estimator frames, the camera)
    field = f'{imu_prefix(name)}frame'
    note = f'{field} {imu.frame} is already in the TF tree; the IMU uses {cfg.lidar.imu_frame}'
    return cfg.lidar.imu_frame, (note,)


def interfaces(
    cfg: SimConfig, robot: RobotProfile, sensors: Sensors, driver_given: bool
) -> Interfaces:
    """Return the topics and frames: each described value wins over the sim's own parameter."""
    odometry = robot.odometry
    described = described_imu(robot, sensors)
    imu = described[1] if described else None
    world_frame = odometry.world_frame or cfg.lio_odom_frame
    body_frame = odometry.body_frame or cfg.lio_body_frame
    frames = robot.frames
    taken = {frames.map, frames.odom, frames.base, cfg.lidar.frame, cfg.camera.frame}
    imu_frame_name, notes = imu_frame(cfg, taken | {world_frame, body_frame}, described)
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
    names = {
        'lio_topic': odometry.topic or cfg.lio_topic,
        'lio_cloud_topic': odometry.cloud_topic or cfg.lio_cloud_topic,
        'lio_odom_frame': world_frame,
        'lio_body_frame': body_frame,
        'imu_topic': imu.topic if imu else cfg.imu_topic,
        'lidar.frame': cfg.lidar.frame,
        'lidar.imu_frame': imu_frame_name,
    }
    missing = [name for name, value in names.items() if not value]
    if missing:  # named in config/sim.yaml or the robot description, never in the code (A2)
        raise ConfigError(
            [f'{name} is empty: set it (config/sim.yaml) or describe it' for name in missing]
        )
    return Interfaces(
        lio_topic=names['lio_topic'],
        cloud_topic=names['lio_cloud_topic'],
        world_frame=world_frame,
        body_frame=body_frame,
        imu_topic=names['imu_topic'],
        imu_frame=imu_frame_name,
        cmd_vel=cmd_vel,
        odom=odom,
        battery=battery,
        cmd_vel_type=cmd_vel_type,
        notes=notes,
    )
