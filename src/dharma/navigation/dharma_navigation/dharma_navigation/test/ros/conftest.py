"""Shared fixtures of the in-process node tests."""

from __future__ import annotations

import math

from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformBroadcaster

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_utils.ros import compat
from dharma_utils.testing import Spinner


@pytest.fixture
def ros():
    """Initialise rclpy for one test."""
    compat.init()
    yield
    compat.try_shutdown()


class World:
    """A helper node: a robot pose on TF, a clear safety scan and avoidance at 20 Hz."""

    def __init__(self, name: str, pose=(0.0, 0.0, 0.0)):
        self.node = rclpy.create_node(name)
        self.pose = pose
        self.blind = False
        self.tf = TransformBroadcaster(self.node)
        self.scan_pub = self.node.create_publisher(SectorScan, 'perception/safety_scan', 10)
        self.avoid_pub = self.node.create_publisher(AvoidanceCommand, 'navigation/avoidance', 10)
        self.node.create_timer(0.05, self.tick)

    def tick(self):
        """Publish the pose, the scan and avoidance."""
        x, y, yaw = self.pose
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(t)
        n = 36
        scan = SectorScan(angle_min=-math.pi, angle_increment=2 * math.pi / n, range_max=8.0)
        scan.header.frame_id = 'base_link'
        scan.header.stamp = t.header.stamp
        scan.ranges = [0.0 if self.blind else 8.0] * n
        self.scan_pub.publish(scan)
        self.avoid_pub.publish(AvoidanceCommand(velocity_scale=1.0))


def spin(*nodes, threads: int = 4) -> Spinner:
    """Spin nodes on a multi-threaded executor in the background."""
    executor = MultiThreadedExecutor(num_threads=threads)
    for node in nodes:
        executor.add_node(node)
    return Spinner(executor)


def call(spinner, node, srv_type, name: str, timeout: float = 10.0, **fields):
    """Call a service from node and return the response."""
    request = srv_type.Request()
    for key, value in fields.items():
        setattr(request, key, value)
    return spinner.call(node.create_client(srv_type, name), request, timeout)
