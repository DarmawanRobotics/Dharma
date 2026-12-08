"""Helpers of the in-process node tests: a fake world, spinning and service calls."""

from __future__ import annotations

from functools import reduce
import math
import time

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import Executor, TimeoutException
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


def spin(*nodes, threads: int = 4, events: bool = False) -> Spinner:
    """Spin nodes in the background: multi-threaded, or on the events executor of main()."""
    # events: rclpy's events executor where it has one (Jazzy), else single-threaded; otherwise
    # the MultiThreadedExecutor of run()
    executor = compat.make_executor(1 if events else threads, events=events)
    for node in nodes:
        executor.add_node(node)
    return Spinner(executor)


def take_as_foxy_and_humble(monkeypatch):
    """Make rclpy take a destroyed subscription as Foxy and Humble do: raise InvalidHandle."""
    take = Executor._take_subscription

    def take_or_raise(self, sub):
        with sub.handle:  # InvalidHandle once the subscription is destroyed
            pass
        return take(self, sub)

    monkeypatch.setattr(Executor, '_take_subscription', take_or_raise)


def ready_handler(executor, topic: str, timeout: float = 5.0):
    """Run the ready callbacks until a message on topic is due; return that handler, not run."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            handler, entity, _ = executor.wait_for_ready_callbacks(timeout_sec=0.1)
        except TimeoutException:
            continue
        if (getattr(entity, 'topic_name', None) or getattr(entity, 'topic', None)) == topic:
            return handler
        handler()
    raise AssertionError(f'no message on {topic}')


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
