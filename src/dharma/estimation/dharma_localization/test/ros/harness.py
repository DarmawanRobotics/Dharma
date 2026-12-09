"""A fake robot for in-process tests: URDF, FAST-LIO, a tilted IMU and a tag detector."""

from __future__ import annotations

import math
import threading

import numpy as np
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
import tf2_ros

from dharma_interfaces.msg import LocalizationStatus
from dharma_localization.localization_node import LocalizationNode
from dharma_utils.math import Pose2D, compose, inverse, make_transform, quat_from_rpy
from dharma_utils.ros import LATCHED, compat
from dharma_utils.ros.convert import transform_stamped
from dharma_utils.ros.tf import GlobalTfListener
from dharma_utils.testing import Collector, Spinner, wait_for

BASE_IMU = make_transform((0.14, -0.02, 0.13), quat_from_rpy(0.0, math.radians(3.0), 0.0))
BASE_CAM = make_transform((0.25, 0.0, 0.1), quat_from_rpy(-math.pi / 2, 0.0, -math.pi / 2))
START_TILT = (math.radians(2.0), math.radians(-1.5))  # base roll, pitch at start
BASE_HEIGHT = 0.35
TAG_IN_MAP = make_transform((2.5, 0.4, 0.5), quat_from_rpy(-math.pi / 2, 0.0, math.pi / 2))
# What the bringup derives from the robot description for this fake FAST-LIO robot
ESTIMATOR = {
    'lio_odom_frame': 'camera_init',
    'lio_body_frame': 'body',
    'imu_frame': 'livox_imu_frame',
    'leveling.imu_topic': 'livox/imu',
    'scan_match.cloud_topic': 'cloud_registered_body',
}


class FakeRobot(Node):
    """Publishes what the robot, FAST-LIO and the detector would; the robot moves in the map."""

    def __init__(
        self,
        name: str,
        imu_topic: str,
        camera: str = 'camera_color_optical_frame',
        imu_mount=None,
        imu_header: str = '',
    ):
        super().__init__(name)
        self.camera = camera
        self.static = tf2_ros.StaticTransformBroadcaster(self)
        self.dynamic = tf2_ros.TransformBroadcaster(self)
        stamp = self.get_clock().now().to_msg()
        static = [
            transform_stamped(BASE_IMU, 'base_link', 'livox_imu_frame', stamp),
            transform_stamped(BASE_CAM, 'base_link', camera, stamp),
        ]
        # imu_mount: the IMU messages come in their own frame, mounted so in livox_imu_frame
        self.imu_frame, self.imu_mount = 'livox_imu_frame', np.eye(4)
        if imu_mount is not None:
            self.imu_frame, self.imu_mount = 'imu_link', imu_mount
            static.append(transform_stamped(imu_mount, 'livox_imu_frame', 'imu_link', stamp))
        self.imu_frame = imu_header or self.imu_frame  # imu_header: a frame with no TF at all
        self.static.sendTransform(static)
        self.imu = self.create_publisher(Imu, imu_topic, 50)
        self.lock = threading.Lock()
        tilt = make_transform(quat=quat_from_rpy(*START_TILT, 0.0))
        self.world_start = compose(make_transform((0.0, 0.0, BASE_HEIGHT)), tilt)  # base at start
        self.robot = Pose2D()  # true planar pose of base in the (level) world = map
        self.tag_visible = False
        self.tag_frame = 'base_map'  # the frame the detector gives the tag in view
        self.create_timer(0.02, self.publish)

    def world_base(self) -> np.ndarray:
        """Return the true 3D base pose: planar motion on the floor, the start tilt kept."""
        with self.lock:
            return compose(self.robot.to_matrix(), self.world_start)

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        world_base = self.world_base()
        init_body = inverse(self.world_start @ BASE_IMU) @ world_base @ BASE_IMU
        out = [transform_stamped(init_body, 'camera_init', 'body', stamp)]
        if self.tag_visible:
            cam_tag = inverse(world_base @ BASE_CAM) @ TAG_IN_MAP
            out.append(transform_stamped(cam_tag, self.camera, self.tag_frame, stamp))
        self.dynamic.sendTransform(out)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, self.imu_frame
        up = (world_base @ BASE_IMU @ self.imu_mount)[:3, :3].T @ np.array([0.0, 0.0, 1.0])  # in g
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = (
            float(v) for v in up
        )
        self.imu.publish(imu)


class Records:
    """A log sink that keeps the records of the node under test."""

    def __init__(self):
        self.records = []

    def emit(self, record):
        self.records.append(record)

    def find(self, message: str) -> list:
        """Return the records with this message."""
        return [r for r in list(self.records) if r.message == message]


class Harness:
    """The node under test, the fake robot and a probe node, spinning in the background."""

    def __init__(self, name: str, overrides: dict, namespace: str = '', **robot):
        compat.init()
        self.namespace = namespace
        values = {**ESTIMATOR, **overrides}
        params = [Parameter(k, value=v) for k, v in values.items()]
        self.node = LocalizationNode(parameter_overrides=params, namespace=namespace)
        self.records = Records()
        self.node.log.sinks.append(self.records)
        self.robot = FakeRobot(f'{name}_robot', self.topic('livox/imu'), **robot)
        self.probe = Node(f'{name}_probe')  # in the root namespace, like RViz
        status = self.topic('localization/status')
        self.status = Collector(self.probe, LocalizationStatus, status, LATCHED)
        self.buffer = tf2_ros.Buffer()
        # no tf2_ros.TransformListener: its QoS event handlers busy-wake this executor on Jazzy
        self.listener = GlobalTfListener(self.buffer, self.probe)
        self.executor = MultiThreadedExecutor(num_threads=6)
        for node in (self.node, self.robot, self.probe):
            self.executor.add_node(node)
        self.spinner = Spinner(self.executor)

    def topic(self, name: str) -> str:
        """Return the full name of a topic or service of the node under test."""
        return f'{self.namespace}/{name}'

    def client(self, srv_type, name: str):
        return self.probe.create_client(srv_type, self.topic(name))

    def call(self, srv_type, name: str, request, timeout: float = 10.0):
        return self.spinner.call(self.client(srv_type, name), request, timeout)

    def bridge_up(self, timeout: float = 10.0) -> bool:
        return wait_for(lambda: self.node.odometry.ready, timeout)

    def state(self) -> int:
        last = self.status.last
        return -1 if last is None else last.state

    def close(self):
        self.spinner.stop()
        for node in (self.node, self.robot, self.probe):
            node.destroy_node()
        compat.try_shutdown()
