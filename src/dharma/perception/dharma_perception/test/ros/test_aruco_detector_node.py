"""In-process test of aruco_detector_node: the markers it publishes come from site/tags."""

from __future__ import annotations

import time

from marker_scene import SIZE, K, aruco_bitmap, facing, render
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
import sensor_msgs.msg as sensor_msgs
from tf2_msgs.msg import TFMessage

from dharma_interfaces.msg import SiteTag, SiteTags
from dharma_perception.aruco_detector_node import ArucoDetectorNode
from dharma_utils.ros import LATCHED, SENSOR, compat

cv2 = pytest.importorskip('cv2')


class Rig:
    """The node, a helper that plays camera and site manager, and the TF frames seen."""

    def __init__(self):
        compat.init()
        self.node = ArucoDetectorNode()
        self.warnings: list[str] = []
        warning = self.node.log.warning
        self.node.log.warning = lambda msg, **kw: (self.warnings.append(msg), warning(msg, **kw))
        self.helper = rclpy.create_node('aruco_test_helper_node')
        self.frames: list[str] = []
        self.helper.create_subscription(TFMessage, '/tf', self._on_tf, 100)
        self.image_pub = self.helper.create_publisher(sensor_msgs.Image, 'image', SENSOR)
        self.info_pub = self.helper.create_publisher(sensor_msgs.CameraInfo, 'camera_info', SENSOR)
        self.tags_pub = self.helper.create_publisher(SiteTags, 'site/tags', LATCHED)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.helper)
        self.image = self._image(4)
        pubs = (self.image_pub, self.info_pub, self.tags_pub)
        ready = time.monotonic() + 5.0  # let discovery match every pair first
        while time.monotonic() < ready and not all(p.get_subscription_count() for p in pubs):
            self.executor.spin_once(timeout_sec=0.05)

    def _on_tf(self, msg: TFMessage):
        self.frames += [t.child_frame_id for t in msg.transforms]

    def _image(self, marker_id: int, dictionary=None) -> sensor_msgs.Image:
        dictionary = cv2.aruco.DICT_4X4_50 if dictionary is None else dictionary
        bitmap = aruco_bitmap(marker_id, dictionary)
        pixels = render(bitmap, facing(), np.array([0.0, 0.0, 1.0]))
        msg = sensor_msgs.Image(height=480, width=640, encoding='mono8', step=640)
        msg.data = pixels.tobytes()
        msg.header.frame_id = 'camera'
        return msg

    def tags(self, *declared: tuple[str, int], family='aruco_4x4_50'):
        tags = [SiteTag(frame=f, id=i, family=family, size=SIZE) for f, i in declared]
        self.tags_pub.publish(SiteTags(site='lobby', tags=tags))

    def frames_seen(self, seconds: float) -> set[str]:
        """Play the camera for seconds and return the TF frames broadcast meanwhile."""
        self.frames.clear()
        info = sensor_msgs.CameraInfo(width=640, height=480, k=K.reshape(-1).tolist())
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.info_pub.publish(info)
            self.image_pub.publish(self.image)
            stop = time.monotonic() + 0.1
            while time.monotonic() < stop:
                self.executor.spin_once(timeout_sec=0.01)
        return set(self.frames)

    def close(self):
        self.executor.shutdown()
        self.helper.destroy_node()
        self.node.destroy_node()
        compat.try_shutdown()


@pytest.fixture
def rig():
    out = Rig()
    yield out
    out.close()


def test_without_site_tags_there_is_no_tf_and_one_warning(rig):
    assert rig.frames_seen(1.5) == set()
    assert len([w for w in rig.warnings if 'site/tags' in w]) == 1  # not one per image


def test_a_declared_marker_is_published_and_a_second_message_replaces_the_table(rig):
    rig.tags(('dock_4', 4))
    assert 'dock_4' in rig.frames_seen(1.5)
    rig.tags(('base_map', 7))
    rig.frames_seen(0.5)  # the new table arrives
    assert rig.frames_seen(1.0) == set()
    rig.image = rig._image(7)
    assert rig.frames_seen(1.5) == {'base_map'}


def test_a_tag_declared_from_the_app_is_detected_under_its_apriltag_ros_frame(rig):
    """record_tag: site/declare_tag republishes site/tags; the new tag36h11 id is seen at once."""
    rig.image = rig._image(300, cv2.aruco.DICT_APRILTAG_36h11)
    rig.tags(('tag36h11:5', 5), family='tag36h11')
    assert rig.frames_seen(1.5) == set()  # in view, not declared yet
    rig.tags(('tag36h11:5', 5), ('tag36h11:300', 300), family='tag36h11')
    rig.frames_seen(0.5)  # the new table arrives
    assert rig.frames_seen(1.5) == {'tag36h11:300'}
