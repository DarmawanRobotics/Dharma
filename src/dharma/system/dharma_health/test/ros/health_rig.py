"""The health monitor in a namespace of its own, a helper publishing its inputs, collectors."""

from __future__ import annotations

import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2

from dharma_health.core.checks.state import Field, LocalizationState, OdometryState
from dharma_health.health_monitor_node import HealthMonitorNode
from dharma_interfaces.msg import (
    ControlStatus,
    HealthStatus,
    LocalizationStatus,
    OdometryStatus,
    SectorScan,
)
from dharma_utils.ros import LATCHED, compat
from dharma_utils.ros.time import to_stamp
from dharma_utils.testing import Collector

QUIET_SYSTEM = [
    Parameter('system.max_temp_c', value=0.0),
    Parameter('system.max_memory_percent', value=0.0),
    Parameter('system.min_disk_free_gb', value=0.0),
    Parameter('system.max_load_per_cpu', value=0.0),
]


class Rig:
    """The monitor in namespace /<name>, a helper publishing its inputs and collecting outputs."""

    def __init__(self, name: str, overrides=(), tf: bool = False):
        self.ns = f'/{name}'
        params = [
            Parameter('sensors.topics', value=['cloud:5.0']),
            Parameter('degradation.rules', value=[f'sensor:{self.ns}/*=0.5']),
            Parameter('period_sec', value=0.2),
            Parameter('startup_grace_sec', value=0.0),
            Parameter('sensors.discover_period_sec', value=0.2),
            Parameter('tf.enabled', value=tf),
            Parameter('driver.enabled', value=False),
            Parameter('odometry.enabled', value=False),
            *QUIET_SYSTEM,
            *overrides,
        ]
        self.node = HealthMonitorNode(namespace=self.ns, parameter_overrides=params)
        self.helper = rclpy.create_node(f'{name}_helper', namespace=self.ns)
        self.status = Collector(self.helper, HealthStatus, 'health/status', LATCHED)
        self.diagnostics = Collector(self.helper, DiagnosticArray, 'diagnostics', 10)
        self.cloud = self.helper.create_publisher(PointCloud2, 'cloud', 10)
        self.odometry = self.helper.create_publisher(OdometryStatus, 'odometry/status', LATCHED)
        self.localization = self.helper.create_publisher(
            LocalizationStatus, 'localization/status', LATCHED
        )
        self.control = self.helper.create_publisher(ControlStatus, 'control/status', LATCHED)
        self.scan = self.helper.create_publisher(SectorScan, 'perception/safety_scan', 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.helper)

    def spin(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.01)

    def now(self) -> float:
        return self.helper.get_clock().now().nanoseconds * 1e-9

    def publish_states(self, odometry=OdometryState.OK, localization=LocalizationState.LOCALIZED):
        self.odometry.publish(OdometryStatus(state=int(odometry), message='test'))
        self.localization.publish(LocalizationStatus(state=int(localization), sigma_xy=0.05))
        self.control.publish(ControlStatus(field=int(Field.CLEAR)))

    def stream(self, seconds: float, age: float, hz: float = 10.0):
        """Publish clouds stamped age seconds in the past, and clear safety scans."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            cloud = PointCloud2()
            cloud.header.stamp = to_stamp(self.now() - age)
            self.cloud.publish(cloud)
            self.scan.publish(SectorScan(angle_increment=0.1, range_max=10.0, ranges=[5.0] * 8))
            self.spin(1.0 / hz)

    def spin_until(self, condition, seconds: float = 5.0) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if condition():
                return True
            self.spin(0.05)
        return condition()

    def diagnostic(self, name: str) -> DiagnosticStatus | None:
        last = self.diagnostics.last
        found = [s for s in (last.status if last else []) if s.name == f'health: {name}']
        return found[0] if found else None

    def close(self):
        self.executor.shutdown()
        self.helper.destroy_node()
        self.node.destroy_node()


def start_rig(name: str, **kwargs) -> Rig:
    compat.init()
    return Rig(name, **kwargs)


def stop_rig(rig: Rig):
    rig.close()
    compat.try_shutdown()
