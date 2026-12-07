"""Test rig: the control mux plus a helper node with publishers, clients and collectors."""

from __future__ import annotations

import math
import threading
import time

from geometry_msgs.msg import Twist
from mux_robot import measured_robot
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from dharma_control.control_mux_node import ControlMuxNode
from dharma_interfaces.msg import ControlStatus, HealthStatus, SectorScan
from dharma_interfaces.srv import SetMode
from dharma_utils.ros import LATCHED, compat
from dharma_utils.testing import Collector, Spinner, wait_for

N = 72


def twist(vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> Twist:
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
    return msg


class Rig:
    """Mux under test, scan producer (10 Hz) and recorders, on one thread like run() spins it."""

    count = 0

    def __init__(self, out_type=Twist, **params):
        Rig.count += 1
        overrides = measured_robot() + [Parameter(k, value=v) for k, v in params.items()]
        self.mux = ControlMuxNode(parameter_overrides=overrides)
        self.helper = rclpy.create_node(f'control_test_helper_{Rig.count}')
        h = self.helper
        self.out = Collector(h, out_type, 'cmd_vel', 100)  # one type per topic and process
        self.status = Collector(h, ControlStatus, 'control/status', LATCHED)
        self.nav = h.create_publisher(Twist, 'control/nav_cmd_vel', 10)
        self.dock = h.create_publisher(Twist, 'control/dock_cmd_vel', 10)
        self.remote = {
            s: h.create_publisher(Twist, f'control/remote/{s}/cmd_vel', 10)
            for s in ('handheld', 'dashboard')
        }
        self.request = h.create_publisher(String, 'control/estop_request', 10)
        self.hw = h.create_publisher(Bool, 'control/hw_estop', 10)
        self.health = h.create_publisher(HealthStatus, 'health/status', 10)
        self.scan_pub = h.create_publisher(SectorScan, 'perception/safety_scan', 10)
        self.set_mode = h.create_client(SetMode, 'control/set_mode')
        self.engage = h.create_client(Trigger, 'control/estop/engage')
        self.release = h.create_client(Trigger, 'control/estop/release')
        self.ranges = [4.0] * N
        self.frame = 'base_link'
        self.scanning = True
        self._lock = threading.Lock()
        h.create_timer(0.1, self.publish_scan)
        # Not a MultiThreadedExecutor: on Jazzy (Fast DDS) it wakes thousands of times a second
        # for QoS event handlers with nothing ready, holds the GIL and delays scans and commands
        # by up to 2 s, so the mux rightly reports a stale field and the tests fail at random.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.mux)
        self.executor.add_node(h)
        self.spinner = Spinner(self.executor)

    def publish_scan(self):
        if not self.scanning:
            return
        msg = SectorScan()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.helper.get_clock().now().to_msg()
        msg.angle_min = -math.pi
        msg.angle_increment = 2 * math.pi / N
        msg.range_max = 4.0
        msg.ranges = [float(r) for r in self.ranges]
        self.scan_pub.publish(msg)

    def call(self, client, request=None):
        return self.spinner.call(client, request or Trigger.Request())

    def mode(self, mode: str, source: str = ''):
        """Switch the mode; on success wait for its status (a status before it may still come)."""
        reply = self.call(self.set_mode, SetMode.Request(mode=mode, source=source))
        if reply.success:
            remote = mode == 'remote'
            want = ControlStatus.MODE_REMOTE if remote else ControlStatus.MODE_AUTO

            def switched(s):
                return s.mode == want and (not remote or not source or s.remote_source == source)

            assert self.wait_status(switched)
        return reply

    def stream(self, pub, msg: Twist, seconds: float, hz: float = 20.0):
        """Publish msg at hz for seconds."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pub.publish(msg)
            time.sleep(1.0 / hz)

    def last_status(self) -> ControlStatus:
        assert self.status.wait(1, 3.0)
        return self.status.last

    def wait_status(self, cond, timeout: float = 3.0) -> bool:
        return wait_for(lambda: self.status.last is not None and cond(self.status.last), timeout)

    def outputs_since(self, start: int) -> list:
        return list(self.out.messages[start:])

    def ready(self, timeout: float = 5.0):
        """Wait for discovery (every publisher matched), the first scans and nav re-armed."""
        assert wait_for(lambda: self.scan_pub.get_subscription_count() > 0, timeout)
        assert wait_for(lambda: self.nav.get_subscription_count() > 0, timeout)
        assert wait_for(lambda: self.dock.get_subscription_count() > 0, timeout)
        assert wait_for(lambda: self.helper.count_publishers('cmd_vel') > 0, timeout)
        for pub in (*self.remote.values(), self.request, self.hw):  # sent before they match: lost
            assert wait_for(lambda pub=pub: pub.get_subscription_count() > 0, timeout)
        assert self.wait_status(lambda s: s.armed and s.field == ControlStatus.FIELD_CLEAR)

    def close(self):
        self.spinner.stop()
        self.helper.destroy_node()
        self.mux.destroy_node()


@pytest.fixture
def make_rig():
    """Return a factory for started rigs (parameters as keyword arguments); tear down after."""
    compat.init()
    rigs = []

    def factory(ready: bool = True, out_type=Twist, **params) -> Rig:
        rig = Rig(out_type, **params)
        rigs.append(rig)
        if ready:
            rig.ready()
        return rig

    yield factory
    for rig in rigs:
        rig.close()
    compat.try_shutdown()
