"""Configuration of lidar_sector_node (parameters input.*, front.*, safety.*, filter.* ...)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_perception.core.config_depth import DepthConfig, PreviewConfig
from dharma_perception.core.config_moving import MovingConfig
from dharma_perception.core.config_side_camera import SideCameraConfig
from dharma_perception.core.config_visibility import VisibilityConfig
from dharma_utils.config import nested, param
from dharma_utils.robot import Footprint

__all__ = [
    'BlindConfig',
    'DepthConfig',
    'FilterConfig',
    'InputConfig',
    'MemoryConfig',
    'MovingConfig',
    'PerceptionConfig',
    'PreviewConfig',
    'SafetyConfig',
    'SectorConfig',
    'SideCameraConfig',
    'ThrottleConfig',
    'VisibilityConfig',
]

LEVEL_SOURCES = ('tf', 'imu', 'none')
LIVOX_TYPES = ('livox', 'livox_custom')  # on input.livox_topic; other adapters: pointcloud_topic


@dataclass(frozen=True)
class InputConfig:
    """Where the points come from."""

    type: str = param(
        '',
        live=False,
        doc='input adapter: livox_custom (or livox), pointcloud2, laserscan, or a registered one',
    )
    livox_topic: str = param('', live=False, doc='Livox CustomMsg topic (livox_custom)')
    pointcloud_topic: str = param(
        '', live=False, doc='PointCloud2 or LaserScan topic (frame fixed to the robot)'
    )
    frame: str = param('', live=False, doc='sensor frame when the header has none')
    timeout_sec: float = param(
        0.5,
        min=0.05,
        max=10.0,
        unit='s',
        live=False,
        doc='no usable cloud for this long: every sector is published BLOCKED',
    )

    def validate(self) -> list[str]:
        """Return the values the robot must name: the adapter and the topic it reads."""
        if not self.type:
            return ['type is not set: name the adapter (livox_custom, pointcloud2, laserscan)']
        topic = 'livox_topic' if self.type in LIVOX_TYPES else 'pointcloud_topic'
        return [] if getattr(self, topic) else [f'{topic} is not set (the {self.type} input)']


@dataclass(frozen=True)
class SectorConfig:
    """Front scan for avoidance (perception/sector_scan)."""

    num_sectors: int = param(32, min=1, max=1440, live=False, doc='sectors over the fov')
    fov_deg: float = param(180.0, min=1.0, max=360.0, unit='deg', live=False, doc='centred ahead')
    range_min: float = param(0.1, min=0.0, max=10.0, unit='m', live=False, doc='closer: ignored')
    range_max: float = param(8.0, min=0.1, max=100.0, unit='m', live=False, doc='free beyond')
    k: int = param(
        2, min=1, max=100, live=False, doc='a sector needs k points; its range is the k-th nearest'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        return [] if self.range_min < self.range_max else ['range_min must be below range_max']


@dataclass(frozen=True)
class SafetyConfig:
    """360 deg scan for the protective field (perception/safety_scan)."""

    enabled: bool = param(True, live=False, doc='publish perception/safety_scan')
    num_sectors: int = param(72, min=4, max=1440, live=False, doc='sectors over 360 deg')
    range_min: float = param(0.1, min=0.0, max=10.0, unit='m', live=False, doc='closer: ignored')
    range_max: float = param(4.0, min=0.1, max=100.0, unit='m', live=False, doc='free beyond')
    k: int = param(
        2, min=1, max=100, live=False, doc='a sector needs k points; its range is the k-th nearest'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        return [] if self.range_min < self.range_max else ['range_min must be below range_max']


@dataclass(frozen=True)
class FilterConfig:
    """Which points are obstacles: self filter, leveling, height band, ground, Livox noise."""

    self_margin: float = param(
        0.05, min=0.0, max=1.0, unit='m', live=False, doc='footprint grown by this is the robot'
    )
    # Per edge (negative: self_margin): a wide band ahead for a LiDAR guard would hide beside the
    # body what a sideways motion runs into. robot.body boxes mask such parts without a band.
    self_margin_side: float = param(
        -1.0, min=-1.0, max=1.0, unit='m', live=False, doc='band beside the body (<0: self_margin)'
    )
    self_margin_rear: float = param(
        -1.0, min=-1.0, max=1.0, unit='m', live=False, doc='band behind the body (<0: self_margin)'
    )
    body_margin: float = param(
        0.02, min=0.0, max=0.3, unit='m', live=False, doc='robot.body parts grown by this'
    )
    level_source: str = param(
        'tf',
        choices=LEVEL_SOURCES,
        live=False,
        doc='tf: odom->base roll/pitch, else IMU; imu: IMU, else odom->base (neither: BLOCKED); '
        'none: assumed level',
    )
    tilt_max_age: float = param(
        0.2, min=0.01, max=5.0, unit='s', live=False, doc='odom->base or IMU this near the cloud'
    )
    imu_fallback: bool = param(
        True, live=False, doc="tf: without odom->base, the robot's IMU levels (memories off)"
    )
    height_min: float = param(
        0.10, min=-1.0, max=3.0, unit='m', live=False, doc='band bottom above the floor'
    )
    height_max: float = param(
        1.60, min=0.0, max=5.0, unit='m', live=False, doc='band top above the floor'
    )
    ground_segmentation: bool = param(
        False, live=False, doc='estimate the floor height per cell (ramps, uneven floors)'
    )
    ground_cell: float = param(
        0.3, min=0.05, max=5.0, unit='m', live=False, doc='ground segmentation cell size'
    )
    ground_max_step: float = param(
        0.05, min=0.0, max=0.5, unit='m', live=False, doc='largest local floor offset accepted'
    )
    floor_fit: bool = param(
        False, live=False, doc='heights above a floor plane fitted within floor_fit_radius'
    )
    floor_fit_radius: float = param(
        1.5, min=0.3, max=10.0, unit='m', live=False, doc='floor fit and near_height_min radius'
    )
    floor_max_offset: float = param(
        0.05, min=0.0, max=0.5, unit='m', live=False, doc='a fit further off the nominal: unused'
    )
    near_height_min: float = param(
        0.10, min=-1.0, max=3.0, unit='m', live=False, doc='band bottom on the fitted floor (near)'
    )
    # A robot that stands at more than one height (the S10 reports it: 0.29 and 0.385 seen) has
    # its floor that far below base_link, not robot.base_height below. robot.body boxes stay at
    # robot.base_height (they move with the body).
    floor_height_topic: str = param(
        '', live=False, doc='std_msgs/Float32, base_link above the floor (m); empty: base_height'
    )
    floor_height_timeout: float = param(
        1.0, min=0.05, max=10.0, unit='s', live=False, doc='older: robot.base_height again'
    )
    floor_height_min: float = param(
        0.10, min=0.0, max=3.0, unit='m', live=False, doc='a lower reported height is not used'
    )
    floor_height_max: float = param(
        0.80, min=0.0, max=3.0, unit='m', live=False, doc='a higher reported height is not used'
    )
    drop_adhesion_noise: bool = param(True, live=False, doc='Livox tag bits 0-1 (glue points)')
    drop_particle_noise: bool = param(True, live=False, doc='Livox tag bits 2-3 (rain, dust)')
    drop_other_noise: bool = param(False, live=False, doc='Livox tag bits 4-5 (other)')
    noise_level: int = param(
        2, min=1, max=2, live=False, doc='drop at this tag confidence: 1 medium, 2 low'
    )

    @property
    def leveled(self) -> bool:
        """Return True when a cloud needs the roll/pitch of the base (BLOCKED without it)."""
        return self.level_source != 'none'

    @property
    def side_margin(self) -> float:
        """Return the self-filter band beside the body (m)."""
        return self.self_margin if self.self_margin_side < 0.0 else self.self_margin_side

    @property
    def rear_margin(self) -> float:
        """Return the self-filter band behind the body (m)."""
        return self.self_margin if self.self_margin_rear < 0.0 else self.self_margin_rear

    def body(self, footprint: Footprint) -> Footprint:
        """Return the footprint grown by the self-filter bands: inside it is the robot."""
        return footprint.grown(self.self_margin, self.rear_margin, self.side_margin)

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if not self.height_min < self.height_max:
            problems.append('height_min must be below height_max')
        if self.floor_fit and not self.near_height_min < self.height_max:
            problems.append('near_height_min must be below height_max')
        return problems


@dataclass(frozen=True)
class MemoryConfig:
    """Short obstacle memory in the odom frame, merged into the safety scan."""

    enabled: bool = param(True, live=False, doc='remember obstacles that left the view')
    memory_sec: float = param(
        10.0, min=0.0, max=60.0, unit='s', live=False, doc='remembered points decay after this'
    )
    radius: float = param(
        5.0,
        min=0.1,
        max=20.0,
        unit='m',
        live=False,
        doc='points this close are remembered (merged only while below the lowest beam)',
    )
    resolution: float = param(
        0.05, min=0.01, max=1.0, unit='m', live=False, doc='memory cell size'
    )
    max_cells: int = param(20000, min=100, max=1000000, live=False, doc='memory size bound')
    lower_fov_deg: float = param(
        -7.0,
        min=-90.0,
        max=0.0,
        unit='deg',
        live=False,
        doc='lowest beam elevation of the sensor (Mid-360: -7), for the near-field blind zone',
    )
    max_jump: float = param(
        0.3, min=0.0, max=10.0, unit='m', live=False, doc='odom jump beyond the motion: forget'
    )


@dataclass(frozen=True)
class BlindConfig:
    """When the LiDAR counts as blind (every sector BLOCKED)."""

    min_points: int = param(
        100, min=0, max=1000000, live=False, doc='fewer valid points in a cloud: blind'
    )
    regions: int = param(
        4, min=1, max=36, live=False, doc='azimuth regions around the sensor z axis'
    )
    min_region_points: int = param(
        0, min=0, max=100000, live=False, doc='fewer points in any region: blind (0: off)'
    )


@dataclass(frozen=True)
class PerceptionConfig:
    """Everything lidar_sector_node reads besides the robot profile."""

    input: InputConfig = nested(InputConfig)
    front: SectorConfig = nested(SectorConfig)
    safety: SafetyConfig = nested(SafetyConfig)
    filter: FilterConfig = nested(FilterConfig)
    memory: MemoryConfig = nested(MemoryConfig)
    blind: BlindConfig = nested(BlindConfig)
    depth: DepthConfig = nested(DepthConfig)
    visibility: VisibilityConfig = nested(VisibilityConfig)
    moving: MovingConfig = nested(MovingConfig)
    side_camera: SideCameraConfig = nested(SideCameraConfig)
    preview: PreviewConfig = nested(PreviewConfig)
    publish_markers: bool = param(True, live=False, doc='perception/obstacles for RViz')

    def validate(self) -> list[str]:
        """Return cross-field problems of every section (build() only calls the top level)."""
        problems = []
        for name in ('front', 'safety', 'filter', 'visibility', 'moving', 'side_camera'):
            problems += [f'{name}.{p}' for p in getattr(self, name).validate()]
        if self.input.type == 'laserscan':  # one point per ray: k 2 loses a leg one ray hits
            problems += [
                f'{name}.k must be 1 with input.type laserscan (one point per ray)'
                for name in ('front', 'safety')
                if getattr(self, name).k > 1
            ]
        if self.visibility.enabled and not self.safety.enabled:
            problems.append('visibility.enabled needs safety.enabled (perception/safety_unseen)')
        if self.moving.enabled and not self.visibility.enabled:  # static: in place on its grid
            problems.append('moving.enabled needs visibility.enabled (the odom grid)')
        if self.side_camera.enabled and not self.safety.enabled:
            problems.append('side_camera.enabled needs safety.enabled (perception/safety_scan)')
        return problems


@dataclass(frozen=True)
class ThrottleConfig:
    """Forwarding rate of image_throttle_node."""

    rate_hz: float = param(
        5.0, min=0.0, max=1000.0, unit='Hz', doc='images forwarded per second (0: every image)'
    )
