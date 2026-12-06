"""Input adapters: the registry, the PointCloud2 and Livox adapters, a core free of vendors."""

from __future__ import annotations

import ast
import math
from pathlib import Path
import sys

from livox_pack import pack
import numpy as np
import pytest
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Header

from dharma_perception.core.config import FilterConfig, PerceptionConfig
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.inputs import (
    INPUTS,
    AdapterUnavailableError,
    BlindInputError,
    InputAdapter,
    InputError,
)
from dharma_utils.math import Pose2D, make_transform
from dharma_utils.robot import RobotProfile
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.ros.time import to_stamp

CORE = Path(__file__).resolve().parents[2] / 'dharma_perception' / 'core'
WALL = np.array([[2.0, y, 0.0] for y in np.linspace(-1.0, 1.0, 9)])
DUST = np.tile([[1.0, 0.0, -0.2]], (5, 1))


def test_built_in_adapters_are_registered():
    """pointcloud2, livox_custom and laserscan are known by name and implement InputAdapter."""
    assert {'pointcloud2', 'livox_custom', 'laserscan'} <= set(INPUTS.names())
    for name in ('pointcloud2', 'livox_custom', 'laserscan'):
        assert issubclass(INPUTS.get(name), InputAdapter)


def test_unknown_adapter_names_the_known_ones():
    """An unknown name raises an error that lists the installed adapters."""
    with pytest.raises(KeyError, match='pointcloud2'):
        INPUTS.get('velodyne_xyz')


def test_pointcloud2_adapter_reads_frame_stamp_and_points():
    """A PointCloud2 becomes a cloud with its header frame, stamp and points."""
    adapter = INPUTS.create('pointcloud2', PerceptionConfig())
    assert adapter.message_type() is PointCloud2 and not adapter.raw
    header = Header(frame_id='lidar_front', stamp=to_stamp(12.5))
    cloud = adapter.read(xyz_cloud(header, WALL))
    assert cloud.frame_id == 'lidar_front' and cloud.stamp == pytest.approx(12.5)
    np.testing.assert_allclose(cloud.xyz, WALL, atol=1e-6)


def test_pointcloud2_adapter_drops_all_zero_points():
    """An organised cloud with a row of all-zero returns gives no point at the sensor origin."""
    header = Header(frame_id='lidar_front')
    rows = np.vstack((WALL, np.zeros_like(WALL)))
    msg = xyz_cloud(header, rows)
    msg.height, msg.width = 2, len(WALL)
    msg.row_step = msg.point_step * len(WALL)
    cloud = INPUTS.create('pointcloud2', PerceptionConfig()).read(msg)
    np.testing.assert_allclose(cloud.xyz, WALL, atol=1e-6)


def laser(ranges, angle_min=0.0, increment=math.pi / 2.0, range_min=0.05) -> LaserScan:
    """A LaserScan in frame laser, range_max 10 m."""
    return LaserScan(
        header=Header(frame_id='laser', stamp=to_stamp(4.25)), angle_min=angle_min,
        angle_increment=increment, range_min=range_min, range_max=10.0, ranges=ranges,
    )  # fmt: skip


def test_laserscan_adapter_turns_ranges_into_points():
    """Each range becomes a point in the scan plane; +inf, NaN and beyond range_max do not."""
    adapter = INPUTS.create('laserscan', PerceptionConfig())
    assert adapter.message_type() is LaserScan and not adapter.raw
    scan = laser([1.0, math.inf, 2.0, math.nan, 12.0], angle_min=-math.pi / 2.0)
    cloud = adapter.read(scan)
    assert cloud.frame_id == 'laser' and cloud.stamp == pytest.approx(4.25)
    np.testing.assert_allclose(cloud.xyz, [[0.0, -1.0, 0.0], [0.0, 2.0, 0.0]], atol=1e-6)
    scan.ranges = [math.inf] * 5
    assert adapter.read(scan).xyz.shape == (0, 3)  # nothing seen: blind, not free


def test_laserscan_adapter_counts_finite_ranges_beyond_range_max_as_no_evidence():
    """Error codes above range_max (65.5) are not seen, +inf is; an all-65.5 scan is blind."""
    adapter = INPUTS.create('laserscan', PerceptionConfig())
    rays = adapter.read(laser([65.5, 12.0, math.inf, 1.0])).rays
    assert rays.seen.tolist() == [False, False, True, True]
    cloud = adapter.read(laser([65.5] * 8, increment=math.pi / 4.0))
    frame = Frame(cloud.xyz, make_transform((0.0, 0.0, 0.2)), cloud.stamp, np.eye(3), Pose2D(),
                  rays=cloud.rays, planar=True)  # fmt: skip
    result = SectorPipeline(PerceptionConfig(), RobotProfile(base_height=0.35)).process(frame)
    assert 'blind' in result.blocked_reason and not result.safety.any()


@pytest.mark.parametrize('range_max', [math.nan, math.inf, -2.0, 0.05, 0.0])
def test_laserscan_adapter_refuses_a_scan_without_a_valid_range_max(range_max):
    """A range_max that is not finite or not above range_min (0.05) raises BlindInputError."""
    scan = laser([1.0, math.inf, 2.0, math.inf])
    scan.range_max = range_max
    with pytest.raises(BlindInputError, match='range_max'):
        INPUTS.create('laserscan', PerceptionConfig()).read(scan)


BAD_ANGLES = [
    ('angle_increment', math.nan), ('angle_increment', math.inf), ('angle_increment', -math.inf),
    ('angle_increment', 0.0), ('angle_increment', 1e6), ('angle_min', math.nan),
    ('angle_min', math.inf),
]  # fmt: skip


@pytest.mark.parametrize(('field', 'value'), BAD_ANGLES)
def test_laserscan_adapter_refuses_a_scan_without_valid_angles(field, value):
    """A non-finite or zero increment, a span past a full turn or a bad angle_min is blind."""
    scan = laser([1.0, math.inf, 2.0, math.inf])
    setattr(scan, field, value)
    with pytest.raises(BlindInputError, match='angle'):
        INPUTS.create('laserscan', PerceptionConfig()).read(scan)


def test_laserscan_adapter_accepts_a_full_turn_with_both_ends():
    """A 360 deg scan that repeats its first azimuth at the end is a valid scan."""
    n = 721
    scan = laser([2.0] * n, angle_min=-math.pi, increment=2.0 * math.pi / (n - 1))
    assert INPUTS.create('laserscan', PerceptionConfig()).read(scan).xyz.shape == (n, 3)


def test_laserscan_adapter_puts_too_close_returns_at_range_min():
    """-inf (REP 117: too close to measure) and a range below range_min give a point there."""
    cloud = INPUTS.create('laserscan', PerceptionConfig()).read(
        laser([-math.inf, 0.01, 0.0, math.inf])
    )
    near = [[0.05, 0.0, 0.0], [0.0, 0.05, 0.0]]  # 0.0 is no return, not an object
    np.testing.assert_allclose(cloud.xyz, near, atol=1e-6)


@pytest.mark.parametrize('range_min', [0.05, 0.0])
def test_laserscan_adapter_drops_a_range_of_zero(range_min):
    """Several 2D drivers report no return as 0.0: no point, so an all-zero scan is blind."""
    scan = laser([0.0, 0.0, -0.5, 0.0], range_min=range_min)
    adapter = INPUTS.create('laserscan', PerceptionConfig())
    np.testing.assert_allclose(adapter.read(scan).xyz, [[-range_min, 0.0, 0.0]], atol=1e-6)
    scan.ranges = [0.0] * 4
    assert adapter.read(scan).xyz.shape == (0, 3)


def test_laserscan_adapter_reports_its_rays_and_its_plane():
    """The cloud is planar, covers its rays, and the NaN and 0.0 rays are gaps, not seen."""
    scan = laser([1.0, math.nan, 0.0, 1.0, -math.inf, math.inf, 1.0], angle_min=-0.75 * math.pi,
                 increment=math.pi / 4.0)  # fmt: skip
    cloud = INPUTS.create('laserscan', PerceptionConfig()).read(scan)
    assert cloud.planar
    rays = cloud.rays
    assert (rays.angle_min, rays.angle_max) == pytest.approx((-0.875 * math.pi, 0.875 * math.pi))
    np.testing.assert_allclose(rays.gaps, [[-0.625 * math.pi, -0.125 * math.pi]])
    assert rays.reach == 10.0  # the scanner's range_max: no free space is seen beyond it


def test_3d_adapters_report_no_rays():
    """A PointCloud2 is judged by its points: no rays, not planar."""
    cloud = INPUTS.create('pointcloud2', PerceptionConfig()).read(xyz_cloud(Header(), WALL))
    assert cloud.rays is None and not cloud.planar


def test_malformed_pointcloud2_raises_an_input_error():
    """A PointCloud2 whose data is shorter than its layout raises InputError."""
    bad = xyz_cloud(Header(frame_id='lidar_front'), WALL)
    bad.data = bytes(bad.data)[:20]
    with pytest.raises(InputError):
        INPUTS.create('pointcloud2', PerceptionConfig()).read(bad)


def test_livox_adapter_reads_the_raw_bytes():
    """Serialized CustomMsg bytes become a cloud with the header frame and stamp."""
    adapter = INPUTS.create('livox_custom', PerceptionConfig())
    assert adapter.raw
    cloud = adapter.read(pack(WALL, 'livox_frame', sec=3, nanosec=500_000_000))
    assert cloud.frame_id == 'livox_frame' and cloud.stamp == pytest.approx(3.5)
    np.testing.assert_allclose(cloud.xyz, WALL, atol=1e-6)


def test_livox_adapter_drops_tagged_noise():
    """Low-confidence particle points (dust) are dropped, and kept when the filter is off."""
    points = np.vstack((WALL, DUST))
    tags = np.zeros(len(points), np.uint8)
    tags[-5:] = 0b1000  # bits 2-3 = 2: low confidence, rain / fog / dust
    data = pack(points, tags=tags)
    dropped = INPUTS.create('livox_custom', PerceptionConfig()).read(data)
    np.testing.assert_allclose(dropped.xyz, WALL, atol=1e-6)
    kept = PerceptionConfig(filter=FilterConfig(drop_particle_noise=False))
    assert len(INPUTS.create('livox_custom', kept).read(data).xyz) == len(points)


def test_garbage_livox_bytes_raise_an_input_error():
    """Bytes that are not a CustomMsg raise InputError."""
    with pytest.raises(InputError):
        INPUTS.create('livox_custom', PerceptionConfig()).read(b'\x00\x01\x00\x00garbage')


def test_livox_adapter_without_the_driver_is_unavailable(monkeypatch):
    """Without livox_ros_driver2 the message type raises AdapterUnavailableError."""
    monkeypatch.setitem(sys.modules, 'livox_ros_driver2', None)
    monkeypatch.setitem(sys.modules, 'livox_ros_driver2.msg', None)
    with pytest.raises(AdapterUnavailableError, match='livox_ros_driver2'):
        INPUTS.create('livox_custom', PerceptionConfig()).message_type()


def test_core_imports_no_vendor_module():
    """No module of the pure core imports a vendor parser or message package."""
    found = []
    for source in sorted(CORE.glob('*.py')):
        for node in ast.walk(ast.parse(source.read_text(encoding='utf-8'))):
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or '']
            else:
                continue
            found += [f'{source.name}: {name}' for name in names if 'livox' in name]
    assert not found
    assert not (CORE / 'livox.py').exists()
