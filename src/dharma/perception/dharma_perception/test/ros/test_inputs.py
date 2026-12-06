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

from dharma_perception.core.config import BlindConfig, FilterConfig, PerceptionConfig
from dharma_perception.core.pipeline import Frame, SectorPipeline
from dharma_perception.inputs import (
    INPUTS,
    AdapterUnavailableError,
    BlindInputError,
    InputAdapter,
    InputError,
)
from dharma_utils.math import Pose2D, default_rng, make_transform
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
    """A LaserScan in frame laser, range_max 10 m, angle_max at its last ray."""
    return LaserScan(
        header=Header(frame_id='laser', stamp=to_stamp(4.25)), angle_min=angle_min,
        angle_max=angle_min + increment * (len(ranges) - 1), angle_increment=increment,
        range_min=range_min, range_max=10.0, ranges=ranges,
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


def shifted(field, steps):
    """Move a field of a scan by steps of its angle_increment."""
    return lambda s: setattr(s, field, getattr(s, field) + steps * s.angle_increment)


def put(field, value):
    """Set a field of a scan."""
    return lambda s: setattr(s, field, value)


def no_step(scan):
    """Every ray at angle_min: angle_increment 0, angle_max equal to angle_min."""
    scan.angle_increment, scan.angle_max = 0.0, scan.angle_min


def over_a_turn(scan):
    """Nine rays a quarter turn apart, angle_max at the last: two full turns."""
    scan.ranges, scan.angle_max = [math.inf] * 9, 8 * scan.angle_increment


INF, NAN = math.inf, math.nan
INVALID_HEADERS = [
    *[('angle_min', put('angle_min', v)) for v in (NAN, INF, -INF)],
    *[('angle_max', put('angle_max', v)) for v in (NAN, INF, -INF)],
    ('angle_max', shifted('angle_max', 2.0)), ('angle_max', shifted('angle_max', -1.5)),
    ('angle_max', shifted('angle_min', 2.0)),  # angle_min moved: angle_max no longer fits
    *[('angle_increment', put('angle_increment', v)) for v in (NAN, INF, -INF, 0.0, 1e6)],
    ('angle_increment', no_step),
    ('angle_max', put('angle_increment', -math.pi / 2.0)),  # rays turn away from angle_max
    ('full turn', over_a_turn),
    *[('range_min', put('range_min', v)) for v in (NAN, INF, -INF, -1.0, -1e-9, 10.0, 20.0)],
    *[('range_max', put('range_max', v)) for v in (NAN, INF, -INF, -2.0, 0.0, 0.05)],
]  # fmt: skip
HEADER_IDS = [f'{field}-{i}' for i, (field, _) in enumerate(INVALID_HEADERS)]


@pytest.mark.parametrize(('field', 'mutate'), INVALID_HEADERS, ids=HEADER_IDS)
def test_laserscan_adapter_refuses_a_scan_with_an_invalid_header(field, mutate):
    """Each invalid angle or range limit raises BlindInputError naming it: BLOCKED, not free."""
    scan = laser([1.0, math.inf, 2.0, math.inf])
    mutate(scan)
    with pytest.raises(BlindInputError, match=field):
        INPUTS.create('laserscan', PerceptionConfig()).read(scan)


def garbage_header(rng) -> LaserScan:
    """A scan of +inf rays whose header has one to five fields invalid for that field."""
    n = int(rng.integers(1, 1441))
    step = float(rng.uniform(1e-3, 2.0 * math.pi / n)) * float(rng.choice((-1.0, 1.0)))
    a0, near, far = float(rng.uniform(-4.0, 4.0)), rng.uniform(0.0, 0.5), rng.uniform(1.0, 30.0)
    scan = LaserScan(angle_min=a0, angle_max=a0 + step * (n - 1), angle_increment=step,
                     range_min=near, range_max=far, ranges=[math.inf] * n)  # fmt: skip
    bad = {
        'angle_min': (NAN, INF, -INF, a0 + 2.5 * step),
        'angle_max': (NAN, INF, -INF, 1e6, scan.angle_max - 2.5 * step),
        'angle_increment': (NAN, INF, -INF, 0.0, 1e6),
        'range_min': (NAN, INF, -INF, -1.0, -1e-9, far, far + 1.0),
        'range_max': (NAN, INF, -INF, 0.0, -1.0, near, near / 2.0),
    }
    for name in rng.choice(sorted(bad), size=int(rng.integers(1, 6)), replace=False):
        setattr(scan, str(name), float(rng.choice(bad[str(name)])))
    return scan


def test_laserscan_garbage_headers_never_give_a_free_sector():
    """Random invalid headers over open space (every ray +inf) leave every sector BLOCKED."""
    rng = default_rng(117)
    config = PerceptionConfig(blind=BlindConfig(min_points=0))  # no blindness to hide behind
    pipeline = SectorPipeline(config, RobotProfile(base_height=0.35))
    adapter = INPUTS.create('laserscan', config)
    for _ in range(300):
        scan = garbage_header(rng)
        try:
            cloud = adapter.read(scan)
        except BlindInputError as error:  # what lidar_sector_node publishes for it
            result = pipeline.blocked(f'input blind: {error}')
        else:
            frame = Frame(cloud.xyz, make_transform((0.0, 0.0, 0.2)), cloud.stamp, np.eye(3),
                          Pose2D(), rays=cloud.rays, planar=True)  # fmt: skip
            result = pipeline.process(frame)
        assert not result.front.any() and not result.safety.any(), scan


@pytest.mark.parametrize('n', [2, 3, 4])
def test_laserscan_sparse_rays_over_open_space_free_no_sector_without_a_ray(n):
    """n +inf rays spread over a full turn (valid header): every sector without a ray BLOCKED."""
    config = PerceptionConfig(blind=BlindConfig(min_points=0))  # no blindness to hide behind
    scan = laser([math.inf] * n, increment=2.0 * math.pi / n)
    cloud = INPUTS.create('laserscan', config).read(scan)
    frame = Frame(cloud.xyz, make_transform((0.0, 0.0, 0.2)), cloud.stamp, np.eye(3), Pose2D(),
                  rays=cloud.rays, planar=True)  # fmt: skip
    pipeline = SectorPipeline(config, RobotProfile(base_height=0.35))
    result = pipeline.process(frame)
    for layout, ranges in ((pipeline.front, result.front), (pipeline.safety, result.safety)):
        start = layout.angle_min + layout.increment * np.arange(layout.num_sectors)
        offset = np.mod(cloud.rays.angles[None, :] - start[:, None] + 1e-6, 2.0 * math.pi)
        ray = (offset <= layout.increment + 2e-6).any(axis=1)
        assert (ranges[~ray] == 0.0).all() and (~ray).sum() >= layout.num_sectors - 2 * n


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
    """The cloud is planar, holds its ray azimuths, and the NaN and 0.0 rays are not seen."""
    scan = laser([1.0, math.nan, 0.0, 1.0, -math.inf, math.inf, 1.0], angle_min=-0.75 * math.pi,
                 increment=math.pi / 4.0)  # fmt: skip
    cloud = INPUTS.create('laserscan', PerceptionConfig()).read(scan)
    assert cloud.planar
    rays = cloud.rays
    np.testing.assert_allclose(rays.angles, -0.75 * math.pi + math.pi / 4.0 * np.arange(7))
    np.testing.assert_array_equal(rays.seen, [1, 0, 0, 1, 1, 1, 1])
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
