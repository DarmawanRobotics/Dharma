"""Configuration of the app's lidar layers: the live scan, the lidar map and the field view."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class LidarConfig:
    """The lidar scan the app draws: few points, sent while the session wants it."""

    topic: str = param(
        'perception/cloud_preview',
        live=False,
        doc='PointCloud2 topic (default: the LiDAR thinned by lidar_sector_node); empty: no scans',
    )
    hz: float = param(5.0, min=0.5, max=20.0, unit='Hz', live=False, doc='scans sent at most')
    max_points: int = param(
        1500, min=10, max=20000, live=False, doc='points of a scan at most, spread evenly'
    )
    range_m: float = param(
        30.0, min=1.0, max=300.0, unit='m', live=False, doc='farther from the lidar: left out'
    )
    self_margin: float = param(
        0.05, min=0.0, max=1.0, unit='m', live=False,
        doc='inside robot.footprint grown by this: the robot itself, left out',
    )  # fmt: skip


@dataclass(frozen=True)
class LidarMapConfig:
    """The lidar map the app draws under the scan: registered clouds kept in voxels."""

    topic: str = param(
        '',
        live=False,
        doc='registered PointCloud2; empty: /cloud_registered with fast_lio, else no map',
    )
    voxel_m: float = param(0.25, min=0.05, max=2.0, unit='m', live=False, doc='voxel edge')
    max_points: int = param(
        12000, min=100, max=50000, live=False, doc='voxels kept at most, the nearest'
    )
    radius_m: float = param(
        40.0, min=5.0, max=300.0, unit='m', live=False, doc='farther from the robot: dropped'
    )
    min_height_m: float = param(
        0.1, min=-5.0, max=5.0, unit='m', live=False, doc='lower: the floor, left out'
    )
    max_height_m: float = param(
        2.0, min=-5.0, max=20.0, unit='m', live=False, doc='higher: the ceiling, left out'
    )
    integrate_hz: float = param(
        1.0, min=0.1, max=10.0, unit='Hz', live=False, doc='clouds added to the map at most'
    )
    period_sec: float = param(
        2.0, min=0.5, max=30.0, unit='s', live=False, doc='the whole map sent every'
    )

    def validate(self) -> list[str]:
        """Return the problems of the height band."""
        if self.min_height_m >= self.max_height_m:
            return ['lidar_map: min_height_m must be below max_height_m']
        return []


@dataclass(frozen=True)
class FieldViewConfig:
    """The protective field the app draws: control_mux_node's zones and blocking points."""

    topic: str = param(
        'control/field_view',
        live=False,
        doc='std_msgs/String JSON of control_mux_node; empty: no field view',
    )
