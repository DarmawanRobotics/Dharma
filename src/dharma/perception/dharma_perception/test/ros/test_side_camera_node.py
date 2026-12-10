"""lidar_sector_node with side_camera.*: the camera's obstacles beside the body in safety_scan."""

from __future__ import annotations

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import numpy as np
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from test_lidar_sector_node import Rig, room

from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.testing import Collector, wait_for

TOPIC = '/side_camera/obstacles'
BESIDE = np.array([[0.0, 0.33, -0.2]] * 3, dtype=np.float32)  # S10: 0.10 m off its side


def camera_rig(**params) -> Rig:
    return Rig(**{
        'side_camera.enabled': True,
        'robot.footprint.front': 0.42,
        'robot.footprint.rear': 0.42,
        'robot.footprint.half_width': 0.23,
        **params,
    })  # fmt: skip


def send(rig: Rig, points, frame: str = 'base_link'):
    """Publish a camera cloud until the node took one."""
    pub = rig.helper.create_publisher(PointCloud2, TOPIC, 10)
    before = rig.node.side_camera._got
    for _ in range(20):  # discovery may drop the first messages
        pub.publish(xyz_cloud(Header(frame_id=frame), points))
        if wait_for(lambda: rig.node.side_camera._got is not before, 0.5):
            return
    raise AssertionError('the node took no side camera cloud')


def beside(scan) -> float:
    """Return the range of the sector left of the body (bearing 90 deg)."""
    rel = (math.pi / 2 + 1e-3 - scan.angle_min) % (2 * math.pi)
    return scan.ranges[int(rel // scan.angle_increment)]


def test_off_by_default_the_camera_topic_is_not_subscribed():
    rig = Rig()
    try:
        assert rig.node.side_camera.beside is None
        wait_for(lambda: False, 0.3)
        assert rig.helper.count_subscribers(TOPIC) == 0
        assert rig.node.side_camera.status() == ('ok', 'off')
    finally:
        rig.close()


def test_a_fresh_point_beside_the_body_is_in_safety_scan_and_a_stale_one_is_not():
    rig = camera_rig(**{'side_camera.max_age': 1.0})
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics')
    try:
        assert wait_for(lambda: rig.helper.count_subscribers(TOPIC) > 0, 5.0)
        _, before = rig.livox(room())
        assert beside(before) > 2.5  # the LiDAR: the room only
        send(rig, BESIDE)
        _, safety = rig.livox(room())
        assert beside(safety) == np.float32(0.33)
        assert min(safety.ranges) == np.float32(0.33)  # nothing else changed
        assert wait_for(lambda: rig.node.side_camera.status()[0] == 'warn', 3.0)  # stale
        _, stale = rig.livox(room())
        assert beside(stale) > 2.5
        assert wait_for(
            lambda: any(
                s.level == DiagnosticStatus.WARN and 'stale' in s.message
                for m in diagnostics.messages
                for s in m.status
            ),
            3.0,
        )
    finally:
        rig.close()


def test_points_far_from_the_body_or_on_it_add_nothing():
    rig = camera_rig()
    try:
        assert wait_for(lambda: rig.helper.count_subscribers(TOPIC) > 0, 5.0)
        far_or_on = np.array([[0.0, 0.70, -0.2], [0.0, 0.1, -0.2]] * 3, dtype=np.float32)
        send(rig, far_or_on)
        _, safety = rig.livox(room())
        assert min(safety.ranges) > 2.5
    finally:
        rig.close()
