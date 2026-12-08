"""perception/cloud_preview: every cloud read, thinned, in its frame and with its stamp."""

from __future__ import annotations

import itertools

from livox_pack import pack
import numpy as np
import pytest
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2, PointField

from dharma_interfaces.msg import SectorScan
from dharma_perception.lidar_sector_node import LidarSectorNode
from dharma_utils.math import make_transform
from dharma_utils.ros import COMMAND, SENSOR, DharmaNode, compat
from dharma_utils.ros.pointcloud import read_xyz
from dharma_utils.ros.time import to_stamp
from dharma_utils.testing import Collector, Spinner, wait_for

NAMES = itertools.count()
STAMP = 1_796_731_691.25  # an S10 clock reading (s)
# The S10's /LIDAR/POINTS: x, y, z, intensity float32, ring uint16, timestamp float64, 26 bytes
S10_FIELDS = (('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7), ('ring', 16, 4))
S10_FIELDS += (('timestamp', 18, 8),)


def s10_cloud(xyz, frame_id: str = 'lidar_link', stamp: float = STAMP) -> PointCloud2:
    """A cloud laid out as the S10's, with the given points."""
    names = [name for name, _, _ in S10_FIELDS]
    formats = ['<f4', '<f4', '<f4', '<f4', '<u2', '<f8']
    offsets = [offset for _, offset, _ in S10_FIELDS]
    point = np.dtype({'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': 26})
    points = np.zeros(len(xyz), dtype=point)
    points['x'], points['y'], points['z'] = np.asarray(xyz, dtype=np.float64).T
    msg = PointCloud2(height=1, width=len(xyz), point_step=26, row_step=26 * len(xyz))
    msg.header.frame_id, msg.header.stamp = frame_id, to_stamp(stamp)
    msg.fields = [PointField(name=n, offset=o, datatype=k, count=1) for n, o, k in S10_FIELDS]
    msg.data = points.tobytes()
    return msg


def ring(n: int) -> np.ndarray:
    """n points on a 3 m circle around the sensor, 0.2 m below it, in scan order."""
    a = np.linspace(-np.pi, np.pi, n, endpoint=False)
    return np.column_stack((3.0 * np.cos(a), 3.0 * np.sin(a), np.full(n, -0.2)))


class Rig:
    """lidar_sector_node on /preview_test/cloud (or raw Livox bytes) and a preview collector."""

    def __init__(self, tf: bool = True, **params):
        compat.init()
        n = next(NAMES)
        defaults = {
            'input.type': 'pointcloud2',
            'input.pointcloud_topic': '/preview_test/cloud',
            'input.timeout_sec': 3.0,
            'filter.level_source': 'none',
        }
        overrides = [Parameter(k, value=v) for k, v in {**defaults, **params}.items()]
        self.node = LidarSectorNode(parameter_overrides=overrides)
        self.helper = DharmaNode(f'preview_test_helper_{n}')
        if tf:
            self.helper.tf_out.send_static([(make_transform(), 'base_link', 'lidar_link')])
        self.cloud = self.helper.create_publisher(PointCloud2, '/preview_test/cloud', SENSOR)
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(self.helper)
        self.spinner = Spinner(executor)
        self.preview = None

    def watch(self) -> Collector:
        """Subscribe perception/cloud_preview as health and the bridge do (best effort)."""
        self.preview = Collector(self.helper, PointCloud2, 'perception/cloud_preview', SENSOR)
        assert wait_for(lambda: self.node._preview_pub.get_subscription_count() > 0, 5.0)
        return self.preview

    def send(self, msg: PointCloud2) -> PointCloud2:
        """Publish msg on the input until a preview comes back; return it."""
        before = len(self.preview.messages)
        for _ in range(20):  # PointCloud2 discovery may drop the first messages
            self.cloud.publish(msg)
            if self.preview.wait(before + 1, 0.5):
                break
        return self.preview.last

    def close(self):
        """Stop spinning and shut down."""
        self.spinner.stop()
        self.helper.destroy_node()
        self.node.destroy_node()
        compat.try_shutdown()


@pytest.fixture
def rig():
    """A rig whose node reads PointCloud2 and keeps 500 points of each cloud."""
    r = Rig(**{'preview.max_points': 500})
    yield r
    r.close()


def test_preview_thins_the_cloud_in_its_frame_and_stamp(rig):
    """10 000 points, some invalid: 500 valid ones spread over the scan, float32 x, y, z."""
    xyz = ring(10_000)
    xyz[1::97] = np.nan  # no return
    xyz[2::89] = 0.0  # the missing returns of an organised cloud
    rig.watch()
    scans = Collector(rig.helper, SectorScan, 'perception/sector_scan', COMMAND)
    assert wait_for(lambda: rig.node._front_pub.get_subscription_count() > 0, 5.0)
    cloud = s10_cloud(xyz)
    cloud.header.stamp.sec, cloud.header.stamp.nanosec = 1_796_731_691, 123_456_789
    preview = rig.send(cloud)
    assert preview.header.frame_id == 'lidar_link'
    stamp = preview.header.stamp  # through float seconds: the cloud's within a microsecond
    assert stamp.sec == 1_796_731_691 and abs(stamp.nanosec - 123_456_789) < 1000
    assert wait_for(lambda: any(s.header.stamp == stamp for s in scans.messages), 3.0)
    assert [(f.name, f.offset, f.datatype) for f in preview.fields] == [
        ('x', 0, PointField.FLOAT32),
        ('y', 4, PointField.FLOAT32),
        ('z', 8, PointField.FLOAT32),
    ]
    points = read_xyz(preview)
    valid = xyz[np.isfinite(xyz).all(axis=1) & (xyz != 0.0).any(axis=1)].astype(np.float32)
    assert len(points) == preview.width == 500
    assert np.array_equal(points[[0, -1]], valid[[0, -1]])  # spread from the first to the last
    index = {tuple(p): i for i, p in enumerate(valid)}
    order = [index[tuple(p)] for p in points]  # only the cloud's own valid points, in order
    assert order == sorted(order) and len(set(order)) == 500
    assert max(np.diff(order)) <= len(valid) // 499 + 1  # evenly over the whole scan


def test_preview_of_livox_bytes_with_the_header_alone():
    """preview.max_points 0: the header alone, here from raw Livox bytes."""
    livox = {'input.type': 'livox_custom', 'input.livox_topic': 'livox/lidar'}
    r = Rig(**livox, **{'preview.max_points': 0})
    try:
        r.watch()
        before = len(r.preview.messages)
        r.node.on_input(pack(ring(720), frame_id='livox_frame', sec=7, nanosec=500))
        assert r.preview.wait(before + 1, 3.0)
        preview = r.preview.last
        assert preview.header.frame_id == 'livox_frame' and preview.width == 0
        assert (preview.header.stamp.sec, preview.header.stamp.nanosec) == (7, 500)
    finally:
        r.close()


def test_preview_only_while_subscribed_and_without_the_mount_tf():
    """No subscriber: nothing built. No mount TF: the scans block, the preview still comes."""
    r = Rig(tf=False)
    try:
        sent = []
        publish = r.node._preview_pub.publish
        r.node._preview_pub.publish = lambda msg: (sent.append(msg), publish(msg))
        r.node.on_input(s10_cloud(ring(100)))
        assert sent == []  # nobody subscribes: no preview is built
        r.watch()
        preview = r.send(s10_cloud(ring(100)))
        assert preview.width == 100 and sent
    finally:
        r.close()


def test_malformed_cloud_gives_no_preview(rig):
    """A cloud the node cannot read is no sign of a working LiDAR: no preview."""
    rig.watch()
    assert rig.send(s10_cloud(ring(50))).width == 50
    count = len(rig.preview.messages)
    bad = s10_cloud(ring(50))
    bad.data = bytes(bad.data)[:100]
    rig.node.on_input(bad)
    assert not rig.preview.wait(count + 1, 0.5)
