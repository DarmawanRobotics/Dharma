"""Configuration of the localization node (parameters, with units and ranges)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import nested, param
from dharma_utils.io import SITES_DIR

GATE_CONFIDENCES = (0.95, 0.99, 0.999)


@dataclass(frozen=True)
class EstimatorConfig:
    """SE(2) EKF over map->odom: drift per motion, gate, uncertainty limits."""

    sigma_xy_per_sqrt_m: float = param(
        0.03, min=0.0, max=1.0, unit='m/sqrt(m)', doc='position drift: 1-sigma after 1 m of travel'
    )
    sigma_yaw_deg_per_sqrt_m: float = param(
        0.1, min=0.0, max=10.0, unit='deg/sqrt(m)', doc='heading drift per metre of travel'
    )
    sigma_yaw_deg_per_sqrt_rad: float = param(
        0.5, min=0.0, max=10.0, unit='deg/sqrt(rad)', doc='heading drift per radian turned'
    )
    gate_confidence: float = param(
        0.99, choices=GATE_CONFIDENCES, doc='chi-square gate (3 dof) of automatic corrections'
    )
    max_sigma_xy: float = param(
        0.5, min=0.01, max=100.0, unit='m', doc='above: state UNCERTAIN (position)'
    )
    max_sigma_yaw_deg: float = param(
        10.0, min=0.1, max=180.0, unit='deg', doc='above: state UNCERTAIN (heading)'
    )
    min_sigma_xy: float = param(
        0.01, min=0.0, max=1.0, unit='m', doc='floor after a correction (no overconfidence)'
    )
    min_sigma_yaw_deg: float = param(
        0.25, min=0.0, max=10.0, unit='deg', doc='heading floor after a correction'
    )
    motion_step_m: float = param(
        0.05,
        min=0.001,
        max=1.0,
        unit='m',
        live=False,
        doc='odometry motion counted in steps (jitter-free)',
    )
    motion_step_deg: float = param(
        2.0, min=0.01, max=45.0, unit='deg', live=False, doc='odometry rotation counted in steps'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if self.min_sigma_xy >= self.max_sigma_xy:
            problems.append('min_sigma_xy must be below max_sigma_xy')
        if self.min_sigma_yaw_deg >= self.max_sigma_yaw_deg:
            problems.append('min_sigma_yaw_deg must be below max_sigma_yaw_deg')
        return problems


@dataclass(frozen=True)
class TagConfig:
    """Fiducial measurements: trust model, recording."""

    max_age_sec: float = param(0.5, min=0.01, max=10.0, unit='s', doc='older detections ignored')
    max_distance_m: float = param(4.0, min=0.1, max=50.0, unit='m', doc='farther tags ignored')
    max_view_angle_deg: float = param(
        60.0, min=1.0, max=89.0, unit='deg', doc='tags seen more obliquely are ignored'
    )
    sigma_xy_at_1m: float = param(
        0.02, min=0.001, max=1.0, unit='m', doc='position sigma at 1 m, grows with distance^2'
    )
    sigma_yaw_deg_at_1m: float = param(
        1.0, min=0.01, max=30.0, unit='deg', doc='heading sigma at 1 m, grows with distance'
    )
    update_hz: float = param(10.0, min=0.5, max=50.0, unit='Hz', live=False, doc='tag checks')
    min_interval_sec: float = param(
        0.5, min=0.0, max=60.0, unit='s', doc='per tag, between two fused detections'
    )
    auto_localize: bool = param(True, doc='while not localized: localize from any visible tag')
    auto_correct: bool = param(True, doc='while localized: fuse visible tags through the gate')
    record_duration_sec: float = param(
        2.0, min=0.2, max=60.0, unit='s', doc='record_tags, record_tag (from its first detection)'
    )
    record_wait_sec: float = param(
        10.0, min=0.0, max=20.0, unit='s', doc='record_tag: the tag may take this long to show'
    )
    record_min_samples: int = param(5, min=1, max=1000, doc='detections needed per tag')
    record_max_std_m: float = param(
        0.05, min=0.001, max=1.0, unit='m', doc='noisier recordings are refused'
    )
    record_max_std_deg: float = param(
        3.0, min=0.01, max=45.0, unit='deg', doc='noisier recordings are refused (heading)'
    )


@dataclass(frozen=True)
class ScanMatchConfig:
    """Optional scan-to-map corrections against the map topic."""

    enabled: bool = param(False, live=False, doc='match the registered cloud against the map')
    cloud_topic: str = param(
        '', live=False, doc='deskewed cloud in the LIO body frame (empty: no scan matching)'
    )
    rate_hz: float = param(
        1.0, min=0.05, max=10.0, unit='Hz', live=False, doc='matches per second, at most'
    )
    min_height_m: float = param(
        0.1, min=-1.0, max=5.0, unit='m', live=False, doc='band above the floor'
    )
    max_height_m: float = param(
        1.5, min=0.0, max=10.0, unit='m', live=False, doc='band above the floor'
    )
    max_range_m: float = param(
        15.0, min=0.5, max=200.0, unit='m', live=False, doc='farther points ignored'
    )
    xy_window_m: float = param(0.3, min=0.05, max=5.0, unit='m', live=False, doc='search window')
    yaw_window_deg: float = param(
        6.0, min=0.5, max=45.0, unit='deg', live=False, doc='search window'
    )
    min_score: float = param(0.5, min=0.0, max=1.0, live=False, doc='mean likelihood needed')
    covariance_scale: float = param(
        4.0,
        min=1.0,
        max=1000.0,
        live=False,
        doc='inflates the match covariance (correlated points)',
    )
    occupied_threshold: int = param(
        65, min=1, max=100, live=False, doc='occupancy value of an obstacle'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        if self.min_height_m >= self.max_height_m:
            return ['min_height_m must be below max_height_m']
        return []


@dataclass(frozen=True)
class LevelingConfig:
    """Gravity alignment of odom from the IMU while the robot stands still."""

    enabled: bool = param(True, live=False, doc='level odom with the IMU (off: odom = base)')
    imu_topic: str = param('', live=False, doc='IMU, turned into imu_frame by TF; empty: no level')
    window_sec: float = param(1.0, min=0.1, max=10.0, unit='s', live=False, doc='still window')
    max_rate_deg_s: float = param(
        3.0, min=0.1, max=90.0, unit='deg/s', live=False, doc='still: gyro rate below this'
    )
    max_accel_spread: float = param(
        0.03, min=0.001, max=0.5, live=False, doc='still: accelerometer std / mean norm below this'
    )
    max_tilt_deg: float = param(
        20.0,
        min=1.0,
        max=60.0,
        unit='deg',
        live=False,
        doc='larger start tilts are refused (wrong frame?)',
    )
    timeout_sec: float = param(
        15.0,
        min=0.0,
        max=600.0,
        unit='s',
        live=False,
        doc='then the bridge goes up unleveled; 0: wait',
    )


@dataclass(frozen=True)
class DockConfig:
    """Localization on the charging pile: resting there, the robot is at the site's docked pose."""

    enabled: bool = param(
        False, live=False, doc="the robot resting on its charging pile is the site's docked pose"
    )
    charge_state_topic: str = param(
        'charge_state',
        live=False,
        doc="the driver's charge_state; relative: robot.driver.namespace",
    )
    settle_sec: float = param(
        3.0, min=0.5, max=60.0, unit='s', doc='charging and still this long: resting on the pile'
    )
    still_m: float = param(
        0.02, min=0.001, max=0.5, unit='m', doc='still: odom->base within this of the window start'
    )
    still_deg: float = param(1.0, min=0.05, max=20.0, unit='deg', doc='still: heading within this')
    sigma_xy: float = param(
        0.02, min=0.001, max=1.0, unit='m', doc='docked pose 1-sigma (position)'
    )
    sigma_yaw_deg: float = param(
        1.0, min=0.05, max=30.0, unit='deg', doc='docked pose 1-sigma (heading)'
    )
    warn_m: float = param(0.1, min=0.0, max=100.0, unit='m', doc='a larger correction warns')
    warn_deg: float = param(3.0, min=0.0, max=180.0, unit='deg', doc='a larger turn warns')
    max_correction_m: float = param(
        3.0, min=0.0, max=1000.0, unit='m', doc='larger and beyond 3 sigma: refused; 0: no limit'
    )
    max_correction_deg: float = param(
        45.0, min=0.0, max=180.0, unit='deg', doc='larger and beyond 3 sigma: refused; 0: no limit'
    )
    auto_record: bool = param(
        True, doc='record the docked pose the first time the robot rests on its pile localized'
    )
    record_max_sigma_xy: float = param(
        0.1, min=0.001, max=10.0, unit='m', doc='auto_record only below (position 1-sigma)'
    )
    record_max_sigma_yaw_deg: float = param(
        3.0, min=0.01, max=180.0, unit='deg', doc='auto_record only below (heading 1-sigma)'
    )
    start_wait_sec: float = param(
        15.0, min=1.0, max=600.0, unit='s', live=False, doc='at start: wait for the pile this long'
    )
    carry_max_gap_sec: float = param(
        30.0,
        min=0.0,
        max=600.0,
        unit='s',
        doc='mode topic: keep the pose over a gap this long; 0: off',
    )
    carry_max_speed: float = param(
        0.3, min=0.0, max=10.0, unit='m/s', doc='not carried when faster at the restart'
    )
    carry_max_turn_deg_s: float = param(
        15.0,
        min=0.0,
        max=360.0,
        unit='deg/s',
        doc='not carried when turning faster at the restart',
    )
    carry_sigma_xy: float = param(
        0.1, min=0.0, max=10.0, unit='m', doc='added to a carried pose (position 1-sigma)'
    )
    carry_sigma_yaw_deg: float = param(
        3.0, min=0.0, max=90.0, unit='deg', doc='added to a carried pose (heading 1-sigma)'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if 0.0 < self.max_correction_m <= self.warn_m:
            problems.append('warn_m must be below max_correction_m')
        if 0.0 < self.max_correction_deg <= self.warn_deg:
            problems.append('warn_deg must be below max_correction_deg')
        return problems


@dataclass(frozen=True)
class LocalizationConfig:
    """Frames of the bridge, files and rates of the localization node."""

    sites_dir: str = param(SITES_DIR, live=False, doc='load_tags paths must be inside')
    tags_file: str = param('', live=False, doc='tags file at start (empty: none until load_tags)')
    lio_odom_frame: str = param('', live=False, doc='LIO world frame (mode bridge: required)')
    lio_body_frame: str = param('', live=False, doc='LIO body frame (mode bridge: required)')
    imu_frame: str = param('', live=False, doc='URDF frame of the LIO body (bridge: required)')
    publish_hz: float = param(
        20.0, min=1.0, max=200.0, unit='Hz', live=False, doc='map->odom on /tf'
    )
    pose_hz: float = param(
        10.0, min=0.0, max=100.0, unit='Hz', live=False, doc='localization/pose; 0: off'
    )
    assume_start_origin: bool = param(
        False, live=False, doc='the odom origin is the map origin at start (no tag needed)'
    )
    estimator: EstimatorConfig = nested(EstimatorConfig)
    tag: TagConfig = nested(TagConfig)
    scan_match: ScanMatchConfig = nested(ScanMatchConfig)
    leveling: LevelingConfig = nested(LevelingConfig)
    dock: DockConfig = nested(DockConfig)
