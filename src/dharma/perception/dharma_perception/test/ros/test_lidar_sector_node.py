"""In-process tests of lidar_sector_node: Livox bytes, PointCloud2, depth camera, BLOCKED paths."""

from __future__ import annotations

import itertools
import math

from depth_scene import l1w_mount, render
from livox_pack import pack
import numpy as np
import pytest
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Header

from dharma_interfaces.msg import SectorScan
from dharma_perception.lidar_sector_node import LidarSectorNode
from dharma_utils.config import ConfigError
from dharma_utils.math import make_transform, quat_from_rpy
from dharma_utils.ros import DharmaNode, compat
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.testing import Collector, Spinner, wait_for

MOUNT_Z = 0.2  # base_link -> livox_frame
BASE_HEIGHT = 0.35
CAMERA = l1w_mount()  # base_link -> camera_depth_optical_frame
LOW_BOX = (1.2, 1.5, -0.15, 0.15, 0.15)  # below the LiDAR, seen by the camera only
NAMES = itertools.count()


def room(n: int = 720, radius: float = 3.0, height: float = 0.3) -> np.ndarray:
    """A round room in livox_frame, height m above the floor."""
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    z = height - BASE_HEIGHT - MOUNT_Z
    return np.column_stack((radius * np.cos(a), radius * np.sin(a), np.full(n, z)))


def box(x: float, height: float = 0.6) -> np.ndarray:
    """Points of a box face x m ahead of the sensor."""
    z = height - BASE_HEIGHT - MOUNT_Z
    return np.array([[x, y, z] for y in np.linspace(-0.1, 0.1, 5)])


class Rig:
    """The node under test, a helper node with TF and collectors, spun in the background."""

    def __init__(self, odom_pitch: float = 0.0, **params):
        compat.init()
        n = next(NAMES)
        defaults = {'input.timeout_sec': 3.0, 'robot.base_height': BASE_HEIGHT}
        overrides = [Parameter(k, value=v) for k, v in {**defaults, **params}.items()]
        self.node = LidarSectorNode(parameter_overrides=overrides)
        self.helper = DharmaNode(f'sector_test_helper_{n}')
        self.helper.tf_out.send_static(
            [
                (make_transform((0.0, 0.0, MOUNT_Z)), 'base_link', 'livox_frame'),
                (
                    make_transform((1.0, 2.0, BASE_HEIGHT), quat_from_rpy(0.0, odom_pitch, 0.5)),
                    'odom',
                    'base_link',
                ),
                (CAMERA, 'base_link', 'camera_depth_optical_frame'),
            ]
        )
        self.front = Collector(self.helper, SectorScan, 'perception/sector_scan')
        self.safety = Collector(self.helper, SectorScan, 'perception/safety_scan')
        self.cloud_pub = self.helper.create_publisher(PointCloud2, '/test/cloud', 10)
        self.depth_pub = self.helper.create_publisher(PointCloud2, '/test/depth', 10)
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(self.helper)
        self.spinner = Spinner(executor)
        assert wait_for(
            lambda: (
                self.node.tf.static('base_link', 'livox_frame') is not None
                and self.node.tf.lookup('odom', 'base_link') is not None
            ),
            5.0,
        )

    def livox(self, points, **kw) -> tuple[SectorScan, SectorScan]:
        """Feed serialized CustomMsg bytes to the node's raw callback; return the next scans."""
        return self._next(lambda: self.node.on_input(pack(points, **kw)))

    def depth(self, points, count: int = 2):
        """Publish a depth cloud until the node filtered count more of them (a frame apart)."""
        header = Header(frame_id='camera_depth_optical_frame')
        for _ in range(count):
            before = self.node._depth_last
            for _ in range(20):  # PointCloud2 discovery may drop the first messages
                self.depth_pub.publish(xyz_cloud(header, points))
                if wait_for(lambda b=before: self.node._depth_last is not b, 0.5):
                    break
            wait_for(lambda: False, 1.0 / 15.0)

    def raw(self, data: bytes) -> tuple[SectorScan, SectorScan]:
        """Feed arbitrary bytes to the raw callback."""
        return self._next(lambda: self.node.on_input(data))

    def cloud(self, msg: PointCloud2) -> tuple[SectorScan, SectorScan]:
        """Publish a PointCloud2 on the input topic; return the next scans."""
        return self._next(lambda: self.cloud_pub.publish(msg))

    def _next(self, send) -> tuple[SectorScan, SectorScan]:
        before = len(self.safety.messages), len(self.front.messages)
        for _ in range(20):  # PointCloud2 discovery may drop the first messages
            send()
            if wait_for(
                lambda: (
                    len(self.safety.messages) > before[0] and len(self.front.messages) > before[1]
                ),
                0.5,
            ):
                break
        return self.front.last, self.safety.last

    def close(self):
        """Stop spinning and shut down."""
        self.spinner.stop()
        self.helper.destroy_node()
        self.node.destroy_node()
        compat.try_shutdown()


@pytest.fixture
def rig():
    """A rig with the default (livox) input."""
    r = Rig()
    yield r
    r.close()


def blocked(scan: SectorScan) -> bool:
    """True when every sector is BLOCKED."""
    return len(scan.ranges) > 0 and all(r <= SectorScan.BLOCKED for r in scan.ranges)


def test_livox_raw_bytes_give_front_and_safety_scans(rig):
    """A box 1 m ahead in raw Livox bytes reaches both scans, in the robot base frame."""
    front, safety = rig.livox(np.vstack((room(), box(1.0))), sec=5, nanosec=7)
    assert front.header.frame_id == safety.header.frame_id == 'base_link'
    assert (front.header.stamp.sec, front.header.stamp.nanosec) == (5, 7)
    assert min(front.ranges) == pytest.approx(1.0, abs=0.01)
    assert len(safety.ranges) == 72 and safety.angle_min == pytest.approx(-math.pi)
    assert min(safety.ranges) == pytest.approx(1.0, abs=0.01)
    assert sorted(safety.ranges)[-1] == pytest.approx(3.0, abs=0.01)


def test_livox_noise_tags_are_dropped(rig):
    """Points tagged low confidence (dust) do not block; the same points untagged do."""
    points = np.vstack((room(), box(1.0)))
    tags = np.zeros(len(points), np.uint8)
    tags[-5:] = 0b1000
    front, _ = rig.livox(points, tags=tags)
    assert min(front.ranges) == pytest.approx(3.0, abs=0.01)


def test_blind_livox_blocks_every_sector(rig):
    """A nearly empty cloud (covered LiDAR) publishes every sector BLOCKED."""
    front, safety = rig.livox(box(2.0))
    assert blocked(safety) and blocked(front)


def test_malformed_livox_bytes_keep_the_node_alive(rig):
    """Garbage and truncated buffers are dropped with an error; the next good scan works."""
    good = pack(np.vstack((room(), box(1.5))))
    for data in (b'', b'\x00\x01\x00\x00garbage', good[:50], good[:-7], b'\x07' * 300):
        rig.node.on_input(data)
    _, safety = rig.livox(np.vstack((room(), box(1.5))))
    assert min(safety.ranges) == pytest.approx(1.5, abs=0.01)


def test_unknown_sensor_frame_blocks():
    """A cloud in a frame without TF to the base is BLOCKED, not read as free."""
    r = Rig()
    try:
        _, safety = r.livox(room(), frame_id='unknown_lidar')
        assert blocked(safety)
    finally:
        r.close()


def test_pitched_body_does_not_block_on_the_floor():
    """Body pitched 3 deg down in odom: the floor seen by the LiDAR is not an obstacle."""
    pitch = math.radians(3.0)
    r = Rig(odom_pitch=pitch)
    try:
        xs, ys = np.meshgrid(np.linspace(-6, 6, 61), np.linspace(-6, 6, 61))
        floor = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, -BASE_HEIGHT)))
        floor = floor[np.hypot(floor[:, 0], floor[:, 1]) > 1.0]
        tilt = make_transform(quat=quat_from_rpy(0.0, pitch, 0.0))[:3, :3]
        sensor = floor @ tilt - [0.0, 0.0, MOUNT_Z]
        front, safety = r.livox(sensor)
        assert not blocked(safety)
        assert all(v == pytest.approx(8.0) for v in front.ranges)
        assert all(v == pytest.approx(4.0) for v in safety.ranges)
    finally:
        r.close()


def test_pointcloud_input_and_malformed_clouds():
    """PointCloud2 input works; a malformed cloud is dropped and the node keeps running."""
    r = Rig(**{'input.type': 'pointcloud2', 'input.pointcloud_topic': '/test/cloud'})
    try:
        header = Header(frame_id='livox_frame')
        front, safety = r.cloud(xyz_cloud(header, np.vstack((room(), box(1.2)))))
        assert min(front.ranges) == pytest.approx(1.2, abs=0.01)
        bad = xyz_cloud(header, room())
        bad.data = bytes(bad.data)[:100]
        count = len(r.safety.messages)
        r.cloud_pub.publish(bad)
        no_fields = PointCloud2(header=header, height=1, width=3, point_step=12, row_step=36)
        r.cloud_pub.publish(no_fields)
        wait_for(lambda: False, 0.3)
        assert len(r.safety.messages) == count  # dropped, nothing published
        _, safety = r.cloud(xyz_cloud(header, np.vstack((room(), box(2.2)))))
        assert min(safety.ranges) == pytest.approx(2.2, abs=0.01)
    finally:
        r.close()


def test_silent_input_publishes_blocked_scans():
    """No livox driver / no data: the watchdog publishes BLOCKED scans after timeout_sec."""
    r = Rig(**{'input.timeout_sec': 0.3})
    try:
        assert r.safety.wait(count=2, timeout=3.0)
        assert blocked(r.safety.last) and blocked(r.front.last)
    finally:
        r.close()


def test_invalid_configuration_refuses_to_start():
    """A bad safety value (inverted range limits) is rejected at start."""
    compat.init()
    try:
        with pytest.raises(Exception, match='range_min'):
            LidarSectorNode(
                parameter_overrides=[
                    Parameter('safety.range_min', value=5.0),
                    Parameter('safety.range_max', value=4.0),
                ]
            )
    finally:
        compat.try_shutdown()


def test_depth_camera_joins_the_scans_and_its_silence_falls_back():
    """A box only the camera sees is in both scans; a silent camera leaves the LiDAR alone."""
    r = Rig(**{'depth.enabled': True, 'depth.topic': '/test/depth', 'memory.enabled': False})
    try:
        _, safety = r.livox(room())
        assert min(safety.ranges) == pytest.approx(3.0, abs=0.15)  # LiDAR alone, not BLOCKED
        r.depth(render(CAMERA, boxes=[LOW_BOX]))
        front, safety = r.livox(room())
        assert min(front.ranges) == pytest.approx(1.2, abs=0.03)
        assert min(safety.ranges) == pytest.approx(1.2, abs=0.03)
        wait_for(lambda: False, 0.5)  # longer than depth.timeout_sec: the camera is silent
        front, safety = r.livox(room())
        assert not blocked(safety)
        assert min(front.ranges) > 2.5
        assert min(safety.ranges) == pytest.approx(1.2, abs=0.06)  # remembered, cell centres
    finally:
        r.close()


def test_required_depth_camera_blocks_without_a_cloud():
    """depth.required: no depth cloud yet, every sector BLOCKED; a cloud releases the scans."""
    r = Rig(**{'depth.enabled': True, 'depth.topic': '/test/depth', 'depth.required': True})
    try:
        front, safety = r.livox(room())
        assert blocked(front) and blocked(safety)
        r.depth(render(CAMERA), count=1)
        _, safety = r.livox(room())
        assert not blocked(safety)
    finally:
        r.close()


def test_unknown_input_type_refuses_to_start():
    """An input type no installed adapter provides is rejected at start, naming the known ones."""
    compat.init()
    try:
        with pytest.raises(ConfigError, match=r'velodyne_xyz.*livox_custom.*pointcloud2'):
            LidarSectorNode(parameter_overrides=[Parameter('input.type', value='velodyne_xyz')])
    finally:
        compat.try_shutdown()


def test_input_type_names_an_adapter():
    """input.type takes an adapter name: livox_custom reads the Livox bytes like livox."""
    r = Rig(**{'input.type': 'livox_custom'})
    try:
        front, _ = r.livox(np.vstack((room(), box(1.0))))
        assert min(front.ranges) == pytest.approx(1.0, abs=0.01)
    finally:
        r.close()


def laserscan(degrees: float = 360.0, ranges=None) -> LaserScan:
    """A LaserScan of the room in livox_frame over degrees centred ahead, 0.5 deg per ray."""
    n = round(degrees * 2.0)
    ranges = np.full(n, 3.0) if ranges is None else ranges
    return LaserScan(
        header=Header(frame_id='livox_frame'), angle_min=-math.radians(degrees) / 2.0,
        angle_max=math.radians(degrees / 2.0 - 0.5), angle_increment=math.radians(0.5),
        range_min=0.1, range_max=30.0, ranges=[float(x) for x in ranges],
    )  # fmt: skip


def at(scan: SectorScan, degrees: float) -> float:
    """Return the range of the sector of scan that holds the azimuth (deg)."""
    rel = (math.radians(degrees) - scan.angle_min) % (2.0 * math.pi)
    return scan.ranges[min(int(rel / scan.angle_increment), len(scan.ranges) - 1)]


def scanner(**params) -> Rig:
    """A rig whose input is a LaserScan on /test/scan (k 1: one point per ray)."""
    scan = {'input.type': 'laserscan', 'input.pointcloud_topic': '/test/scan'}
    return Rig(**scan, **{'front.k': 1, 'safety.k': 1, **params})


def test_laserscan_input_gives_a_safety_scan_and_an_empty_scan_blocks():
    """A box 1.2 m ahead reaches the safety scan; all inf is free; -inf ahead is not free."""
    r = scanner()
    try:
        pub = r.helper.create_publisher(LaserScan, '/test/scan', 10)
        ranges = np.full(720, 3.0)
        ranges[357:364] = 1.2  # angle 0 is index 360
        front, safety = r._next(lambda: pub.publish(laserscan(ranges=ranges)))
        assert not blocked(safety)
        assert min(safety.ranges) == pytest.approx(1.2, abs=0.01)
        assert min(front.ranges) == pytest.approx(1.2, abs=0.01)
        front, safety = r._next(lambda: pub.publish(laserscan(ranges=np.full(720, math.inf))))
        assert min(safety.ranges) == pytest.approx(4.0) and min(front.ranges) == pytest.approx(8.0)
        scan = laserscan(ranges=np.where(ranges < 2.0, -math.inf, ranges))  # REP 117: too close
        scan.range_min = 0.6  # beyond the footprint: a too-close return is not self-filtered
        front, safety = r._next(lambda: pub.publish(scan))
        assert min(safety.ranges) == pytest.approx(0.6, abs=0.01)  # not free
    finally:
        r.close()


def test_laserscan_sectors_without_rays_or_valid_ranges_are_blocked():
    """A 270 deg scan: the rear BLOCKED; NaN or 0.0 rays ahead: those sectors BLOCKED too."""
    r = scanner()
    try:
        pub = r.helper.create_publisher(LaserScan, '/test/scan', 10)
        front, safety = r._next(lambda: pub.publish(laserscan(270.0)))
        assert not blocked(safety) and at(safety, 0.0) > 2.5 and at(safety, 120.0) > 2.5
        assert at(safety, 180.0) <= SectorScan.BLOCKED and at(safety, 150.0) <= SectorScan.BLOCKED
        assert min(front.ranges) > SectorScan.BLOCKED  # the front scan is within the 270 deg
        for invalid in (math.nan, 0.0):
            ranges = np.full(720, 3.0)
            ranges[340:381] = invalid  # -10 .. +10 deg: a cover on the window
            _, safety = r._next(lambda rs=ranges: pub.publish(laserscan(ranges=rs)))
            assert at(safety, 0.0) <= SectorScan.BLOCKED
            assert at(safety, 90.0) > 2.5 and at(safety, 180.0) > 2.5
    finally:
        r.close()


def test_laserscan_without_ranges_blocks_with_blind_min_points_0():
    """An empty ranges[] gives no evidence: every sector BLOCKED, even with blind.min_points 0."""
    r = scanner(**{'blind.min_points': 0})
    try:
        pub = r.helper.create_publisher(LaserScan, '/test/scan', 10)
        front, safety = r._next(lambda: pub.publish(laserscan(ranges=[])))
        assert blocked(safety) and blocked(front)
    finally:
        r.close()


def test_laserscan_plane_outside_the_height_band_blocks():
    """The scan plane 0.55 m above the floor, filter.height_min 0.6: every sector BLOCKED."""
    r = scanner(**{'filter.height_min': 0.6})
    try:
        pub = r.helper.create_publisher(LaserScan, '/test/scan', 10)
        front, safety = r._next(lambda: pub.publish(laserscan()))
        assert blocked(safety) and blocked(front)
    finally:
        r.close()


def test_laserscan_without_a_valid_range_max_blocks_at_once():
    """A range_max of NaN or inf blocks every sector on that scan, not after input.timeout_sec."""
    r = scanner(**{'input.timeout_sec': 10.0})
    try:
        pub = r.helper.create_publisher(LaserScan, '/test/scan', 10)
        for range_max in (math.nan, math.inf):
            assert not blocked(r._next(lambda: pub.publish(laserscan()))[1])
            scan = laserscan(ranges=np.full(720, math.inf))
            scan.range_max = range_max
            pub.publish(scan)
            assert wait_for(lambda: blocked(r.safety.last) and blocked(r.front.last), 2.0)
    finally:
        r.close()
