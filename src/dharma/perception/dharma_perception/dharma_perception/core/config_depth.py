"""Configuration of lidar_sector_node's depth camera (depth.*) and preview (preview.*)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class DepthConfig:
    """A depth camera's cloud merged into both scans: the low obstacles near the robot."""

    enabled: bool = param(False, live=False, doc='merge a depth camera cloud into both scans')
    topic: str = param(
        '/camera/camera/depth/color/points', live=False, doc='PointCloud2 of the depth camera'
    )
    frame: str = param(
        'camera_depth_optical_frame', live=False, doc='camera frame when the header has none'
    )
    timeout_sec: float = param(
        0.3,
        min=0.05,
        max=5.0,
        unit='s',
        live=False,
        doc='an older cloud is not merged: the scans come from the LiDAR alone',
    )
    required: bool = param(
        False, live=False, doc='no usable depth cloud: every sector BLOCKED (false: LiDAR alone)'
    )
    range_max: float = param(
        3.0,
        min=0.2,
        max=20.0,
        unit='m',
        live=False,
        doc='farther from the camera: dropped (the stereo depth error grows with range squared)',
    )
    min_points: int = param(
        200,
        min=0,
        max=10000000,
        live=False,
        doc='fewer points in a cloud (robot body excluded): the camera is blind, not merged',
    )
    cell_size: float = param(
        0.05, min=0.01, max=1.0, unit='m', live=False, doc='obstacle cell edge length'
    )
    cell_points: int = param(
        4,
        min=1,
        max=1000,
        live=False,
        doc='an obstacle needs this many points in one cell (a stereo speckle is one point)',
    )
    confirm_radius: float = param(
        0.15,
        min=0.0,
        max=2.0,
        unit='m',
        live=False,
        doc='an obstacle cell needs one this close in the previous cloud too (0: off)',
    )
    memory_sec: float = param(
        6.0,
        min=0.0,
        max=60.0,
        unit='s',
        live=False,
        doc='camera obstacles stay this long while out of its view, below the LiDAR (0: off)',
    )
    floor_fit: bool = param(
        True, live=False, doc='heights above the floor the camera sees (mount, body pitch)'
    )
    floor_max_tilt_deg: float = param(
        5.0,
        min=0.0,
        max=30.0,
        unit='deg',
        live=False,
        doc='a fitted floor tilted more than this from the nominal one is not used',
    )
    floor_max_offset: float = param(
        0.05,
        min=0.0,
        max=1.0,
        unit='m',
        live=False,
        doc='a fitted floor further than this from the nominal one under the robot is not used',
    )


@dataclass(frozen=True)
class PreviewConfig:
    """perception/cloud_preview: every cloud read, thinned, for viewers and health_monitor_node."""

    max_points: int = param(
        4000, min=0, max=100000, live=False, doc='points per cloud, spread evenly (0: header only)'
    )
