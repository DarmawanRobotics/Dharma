"""Configuration of sim_robot_node (parameters lidar.*, odometry.*, latency.* and the rest)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import nested, param


@dataclass(frozen=True)
class LidarConfig:
    """The simulated LiDAR and its mount (URDF base_link -> frame -> IMU)."""

    rate_hz: float = param(10.0, min=0.5, max=50.0, unit='Hz', live=False, doc='scans per second')
    frame: str = param('livox_frame', live=False, doc='URDF frame of the LiDAR')
    imu_frame: str = param(
        'livox_imu_frame', live=False, doc='URDF frame of the built-in IMU, unless described'
    )
    mount_xyz: tuple[float, ...] = param(
        (0.13011, -0.02329, 0.17598), unit='m', live=False, doc='lidar.frame in base_link'
    )
    imu_xyz: tuple[float, ...] = param(
        (0.011, 0.02329, -0.04412),
        unit='m',
        live=False,
        doc='IMU in lidar.frame (Livox Mid-360 manual; FAST-LIO extrinsic_T is its negative)',
    )
    azimuth_rays: int = param(360, min=8, max=3600, live=False, doc='rays per ring over 360 deg')
    rings: int = param(16, min=1, max=128, live=False, doc='elevations over the vertical fov')
    fov_min_deg: float = param(-7.0, min=-90.0, max=90.0, unit='deg', live=False, doc='lowest')
    fov_max_deg: float = param(52.0, min=-90.0, max=90.0, unit='deg', live=False, doc='highest')
    range_min: float = param(0.1, min=0.0, max=10.0, unit='m', live=False, doc='closer: no return')
    range_max: float = param(40.0, min=0.5, max=500.0, unit='m', live=False, doc='no return')
    noise_m: float = param(
        0.01, min=0.0, max=1.0, unit='m', live=False, doc='range noise, 1 sigma'
    )
    point_dropout: float = param(
        0.0, min=0.0, max=1.0, live=False, doc='fraction of returns lost at random'
    )
    floor_returns: bool = param(True, live=False, doc='rays pointing down hit the floor')

    @property
    def imu_in_base(self) -> tuple[float, float, float]:
        """Return the IMU (FAST-LIO body) in base_link: mount + imu_xyz (no rotation)."""
        return tuple(float(m + i) for m, i in zip(self.mount_xyz, self.imu_xyz))

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if len(self.mount_xyz) != 3 or len(self.imu_xyz) != 3:
            problems.append('mount_xyz and imu_xyz need three values')
        if self.fov_min_deg >= self.fov_max_deg:
            problems.append('fov_min_deg must be below fov_max_deg')
        if self.range_min >= self.range_max:
            problems.append('range_min must be below range_max')
        return problems


@dataclass(frozen=True)
class OdometryNoiseConfig:
    """Drift of the simulated LiDAR-inertial odometry, per metre travelled."""

    sigma_x: float = param(
        0.005, min=0.0, max=1.0, unit='m/sqrt(m)', live=False, doc='along-track noise'
    )
    sigma_y: float = param(
        0.005, min=0.0, max=1.0, unit='m/sqrt(m)', live=False, doc='cross-track noise (slip)'
    )
    sigma_yaw_deg: float = param(
        0.1, min=0.0, max=10.0, unit='deg/sqrt(m)', live=False, doc='heading noise'
    )
    scale_error: float = param(
        0.0, min=-0.5, max=0.5, live=False, doc='measured / true distance - 1'
    )
    yaw_bias_deg_per_m: float = param(
        0.0, min=-10.0, max=10.0, unit='deg/m', live=False, doc='heading bias'
    )
    rotation_weight: float = param(
        0.2, min=0.0, max=10.0, unit='m/rad', live=False, doc='turning counts as this travel'
    )


@dataclass(frozen=True)
class LatencyConfig:
    """Sensor stamps are t - latency; commands act latency after they arrive."""

    lidar_sec: float = param(0.05, min=0.0, max=1.0, unit='s', live=False, doc='cloud age')
    odometry_sec: float = param(0.01, min=0.0, max=1.0, unit='s', live=False, doc='pose age')
    camera_sec: float = param(
        0.08, min=0.0, max=1.0, unit='s', live=False, doc='tag age: the image and its detection'
    )
    command_sec: float = param(0.02, min=0.0, max=1.0, unit='s', live=False, doc='cmd_vel delay')


@dataclass(frozen=True)
class CameraConfig:
    """A camera with a fiducial detector: the world's tags it sees, as TF camera -> tag."""

    rate_hz: float = param(
        10.0, min=0.0, max=60.0, unit='Hz', live=False, doc='detections per second (0: off)'
    )
    frame: str = param(
        'camera_color_optical_frame',
        live=False,
        doc='optical frame (z ahead) the tags are under, static in base_link',
    )
    mount_xyz: tuple[float, ...] = param(
        (0.30, 0.0, 0.25), unit='m', live=False, doc='camera in base_link'
    )
    yaw_deg: float = param(
        0.0, min=-180.0, max=180.0, unit='deg', live=False, doc='0: forward, 180: rear camera'
    )
    fov_deg: float = param(
        80.0, min=1.0, max=180.0, unit='deg', live=False, doc='horizontal field of view'
    )
    range_min: float = param(
        0.25, min=0.0, max=10.0, unit='m', live=False, doc='closer the tag fills the image'
    )
    range_max: float = param(4.0, min=0.1, max=50.0, unit='m', live=False, doc='detection range')
    max_incidence_deg: float = param(
        70.0, min=1.0, max=89.0, unit='deg', live=False, doc='a plate seen more obliquely: lost'
    )
    noise_m: float = param(0.003, min=0.0, max=0.5, unit='m', live=False, doc='position noise')
    noise_deg: float = param(0.5, min=0.0, max=20.0, unit='deg', live=False, doc='yaw noise')

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if len(self.mount_xyz) != 3:
            problems.append('mount_xyz needs three values')
        if self.range_min >= self.range_max:
            problems.append('range_min must be below range_max')
        return problems


@dataclass(frozen=True)
class SimConfig:
    """Everything sim_robot_node reads besides the robot profile."""

    world_file: str = param('', live=False, doc='world YAML path or name in config/worlds')
    scenario_file: str = param('', live=False, doc='scenario YAML path or name; empty: none')
    robot_ns: str = param(
        '', live=False, doc='driver namespace: /<ns>/cmd_vel, odom; empty: relative names'
    )
    seed: int = param(0, min=0, max=2**31 - 1, live=False, doc='RNG seed (a scenario may set it)')
    rate_hz: float = param(100.0, min=5.0, max=1000.0, unit='Hz', live=False, doc='physics')
    odom_rate_hz: float = param(20.0, min=1.0, max=500.0, unit='Hz', live=False, doc='lio_topic')
    imu_rate_hz: float = param(50.0, min=0.0, max=500.0, unit='Hz', live=False, doc='0: off')
    imu_topic: str = param(
        'livox/imu', live=False, doc='IMU (sensor_msgs/Imu, in g), unless robot.* describes one'
    )
    max_dt: float = param(
        0.1, min=0.001, max=1.0, unit='s', live=False, doc='longest physics step (stalls)'
    )
    cmd_timeout_sec: float = param(
        0.5, min=0.05, max=10.0, unit='s', live=False, doc='older command: the body stops'
    )
    obstacle_radius: float = param(0.25, min=0.01, max=5.0, unit='m', doc='sim/obstacles size')
    obstacle_height: float = param(1.7, min=0.01, max=5.0, unit='m', doc='sim/obstacles height')
    battery_start: float = param(0.9, min=0.0, max=1.0, live=False, doc='charge at start')
    battery_drain_per_hour: float = param(
        0.2, min=0.0, max=10.0, live=False, doc='charge lost per hour'
    )
    charge_per_hour: float = param(
        1.0, min=0.0, max=100.0, live=False, doc='charge gained per hour on the dock'
    )
    initial_pose_hz: float = param(
        0.0,
        min=0.0,
        max=10.0,
        unit='Hz',
        live=False,
        doc='true pose on initialpose while localization is NONE (hides its faults); 0: off',
    )
    lio_topic: str = param(
        'Odometry', live=False, doc='LIO odometry topic, unless robot.odometry.topic is set'
    )
    lio_cloud_topic: str = param(
        'cloud_registered_body',
        live=False,
        doc='deskewed cloud in the body frame, unless robot.odometry.cloud_topic',
    )
    lio_odom_frame: str = param(
        'camera_init', live=False, doc='LIO world frame, unless robot.odometry.world_frame is set'
    )
    lio_body_frame: str = param(
        'body', live=False, doc='LIO body frame (the IMU), unless robot.odometry.body_frame is set'
    )
    lidar: LidarConfig = nested(LidarConfig)
    odometry: OdometryNoiseConfig = nested(OdometryNoiseConfig)
    latency: LatencyConfig = nested(LatencyConfig)
    camera: CameraConfig = nested(CameraConfig)
