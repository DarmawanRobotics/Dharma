"""Helpers of the in-process node tests: a fake world, spinning and service calls."""

from __future__ import annotations

from functools import reduce
import math
import threading

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from tf2_ros import TransformBroadcaster

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_utils.robot import MEASURED, RobotProfile
from dharma_utils.ros import compat
from dharma_utils.testing import Spinner


class World:
    """A helper node: a robot pose on TF (unless hidden), a clear safety scan, avoidance, 20 Hz."""

    def __init__(self, name: str, pose=(0.0, 0.0, 0.0)):
        self.node = rclpy.create_node(name)
        self.pose = pose
        self.blind = False
        self.unseen = None  # (from, to) deg: the sectors in between have no data (NaN)
        self.hidden = False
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
        if not self.hidden:
            self.tf.sendTransform(t)
        n = 36
        scan = SectorScan(angle_min=-math.pi, angle_increment=2 * math.pi / n, range_max=8.0)
        scan.header.frame_id = 'base_link'
        scan.header.stamp = t.header.stamp
        scan.ranges = [0.0 if self.blind else 8.0] * n
        if self.unseen is not None:
            lo, hi = self.unseen
            for i in range(n):
                centre = math.degrees(scan.angle_min + (i + 0.5) * scan.angle_increment)
                if (centre - lo) % 360.0 < (hi - lo) % 360.0 or hi - lo >= 360.0:
                    scan.ranges[i] = math.nan
        self.scan_pub.publish(scan)
        self.avoid_pub.publish(AvoidanceCommand(velocity_scale=1.0))


def measured_robot() -> list[Parameter]:
    """Return the robot.* parameters a moving node needs measured, at their default values."""
    profile = RobotProfile()
    return [
        Parameter(f'robot.{name}', value=float(reduce(getattr, name.split('.'), profile)))
        for name in MEASURED
    ]


def measured_args() -> list[str]:
    """Return measured_robot() as command line arguments (-p name:=value)."""
    return [arg for p in measured_robot() for arg in ('-p', f'{p.name}:={p.value}')]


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


def listen(node, msg_type, topic: str, callback, qos=10):
    """Subscribe without QoS event handlers: they busy-wake the executor the tested node is on."""
    return node.create_subscription(
        msg_type, topic, callback, qos, event_callbacks=compat.no_event_handlers()
    )


class Inbox:
    """Keep every message on a topic (listen(), not the Collector of dharma_utils)."""

    def __init__(self, node, msg_type, topic: str, qos=10):
        self.messages: list = []
        self._lock = threading.Lock()
        listen(node, msg_type, topic, self._on_msg, qos)

    def _on_msg(self, msg):
        with self._lock:
            self.messages.append(msg)

    @property
    def last(self):
        """The newest message, or None."""
        with self._lock:
            return self.messages[-1] if self.messages else None
