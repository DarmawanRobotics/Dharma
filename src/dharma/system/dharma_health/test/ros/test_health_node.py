"""health_monitor_node in-process: HealthStatus, DiagnosticArray, stamp ages, states, nodes, TF."""

from __future__ import annotations

import time
from types import SimpleNamespace

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster

from dharma_health.core.checks.driver import Endpoint
from dharma_health.core.checks.state import Field, LocalizationState, OdometryState
from dharma_health.core.stamp import cdr_stamp
from dharma_health.health_monitor_node import HealthMonitorNode
from dharma_health.utils.convert import endpoint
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
        self.executor = compat.make_executor(1, events=True)  # as main() runs it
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


def test_old_stamps_not_localized_then_ok_then_lost():
    """H1 and #9 through the node: typed status, speed scale and one diagnostic per check."""
    rig = start_rig('health_flow')
    try:
        rig.publish_states(localization=LocalizationState.NONE)
        rig.stream(2.0, age=2.0)
        status = rig.status.last
        assert status.level == HealthStatus.WARN
        cloud = f'{rig.ns}/cloud'
        assert any(line.startswith(f'{cloud} stamps 2.') for line in status.issues)
        assert 'not localized' in status.issues
        assert abs(status.speed_scale - 0.5) < 1e-6
        diag = rig.diagnostic(f'sensor:{cloud}')
        assert diag is not None and diag.level == DiagnosticStatus.WARN
        assert {kv.key for kv in diag.values} >= {'hz', 'min_hz', 'age_sec'}

        rig.publish_states()
        rig.stream(1.0, age=0.01)
        status = rig.status.last
        assert status.level == HealthStatus.OK, status.issues
        assert status.speed_scale == 1.0 and list(status.issues) == []
        assert rig.diagnostic('state:localization').level == DiagnosticStatus.OK

        rig.publish_states(odometry=OdometryState.LOST)
        rig.stream(0.6, age=0.01)
        status = rig.status.last
        assert status.level == HealthStatus.ERROR and status.speed_scale == 0.0
        assert status.issues[0] == 'odometry lost: test'
    finally:
        stop_rig(rig)


def test_silent_odometry_warns_then_stops_then_recovers():
    """Owner, 2026-12-06: silent beyond 0.5 s warns, beyond 2.0 s the robot holds."""
    overrides = [
        Parameter('odometry.enabled', value=True),
        Parameter('odometry.topic', value='odom'),
    ]
    rig = start_rig('health_odom', overrides=overrides)
    odom = rig.helper.create_publisher(Odometry, 'odom', 10)
    name = f'odometry:{rig.ns}/odom'

    def level():
        diag = rig.diagnostic(name)
        return None if diag is None else diag.level

    def feed(seconds, odometry=True):
        """Keep clouds, clear scans and states healthy; publish odometry only when asked."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rig.publish_states()
            cloud = PointCloud2()
            cloud.header.stamp = to_stamp(rig.now())
            rig.cloud.publish(cloud)
            rig.scan.publish(SectorScan(angle_increment=0.1, range_max=10.0, ranges=[5.0] * 8))
            if odometry:
                odom.publish(Odometry())
            rig.spin(0.05)

    def status_is(level_, scale):
        last = rig.status.last
        return last is not None and last.level == level_ and last.speed_scale == scale

    try:
        feed(1.0)
        assert level() == DiagnosticStatus.OK
        assert status_is(HealthStatus.OK, 1.0), rig.status.last
        end = time.monotonic() + 1.5
        while level() != DiagnosticStatus.WARN and time.monotonic() < end:
            feed(0.05, odometry=False)
        assert level() == DiagnosticStatus.WARN
        assert 'odom silent for' in rig.diagnostic(name).message
        end = time.monotonic() + 3.0
        while level() != DiagnosticStatus.ERROR and time.monotonic() < end:
            feed(0.05, odometry=False)
        assert level() == DiagnosticStatus.ERROR
        feed(0.5, odometry=False)
        status = rig.status.last
        assert status.level == HealthStatus.ERROR and status.speed_scale == 0.0
        assert len(status.issues) == 1 and 'odom silent for' in status.issues[0], status.issues
        feed(0.6)
        assert level() == DiagnosticStatus.OK
        assert status_is(HealthStatus.OK, 1.0), rig.status.last
    finally:
        stop_rig(rig)


def test_blind_safety_scan_is_an_error():
    rig = start_rig('health_blind')
    try:
        rig.publish_states()
        for _ in range(6):
            rig.scan.publish(SectorScan(ranges=[0.0] * 8))
            rig.spin(0.1)
        assert rig.diagnostic('state:safety_scan').level == DiagnosticStatus.ERROR
        assert rig.status.last.speed_scale == 0.0
    finally:
        stop_rig(rig)


def test_expected_node_in_another_namespace_is_missing():
    """#13: the same node name in a different namespace does not count."""
    expected = Parameter('nodes.expected', value=['/health_nodes/peer'])
    rig = start_rig('health_nodes', overrides=[expected])
    try:
        other = rclpy.create_node('peer', namespace='/health_nodes_elsewhere')
        rig.executor.add_node(other)
        rig.spin(0.8)
        assert rig.diagnostic('node:/health_nodes/peer').level == DiagnosticStatus.ERROR
        peer = rclpy.create_node('peer', namespace='/health_nodes')
        rig.executor.add_node(peer)
        rig.spin(0.8)
        assert rig.diagnostic('node:/health_nodes/peer').level == DiagnosticStatus.OK
        other.destroy_node()
        peer.destroy_node()
    finally:
        stop_rig(rig)


def test_tf_edge_with_a_steady_offset_is_a_clock_problem():
    """T1-T5: an edge updated at 20 Hz but stamped 1.8 s in the past."""
    rig = start_rig('health_tf', tf=True)
    try:
        broadcaster = TransformBroadcaster(rig.helper)
        parent, child = 'health_tf_lidar_odom', 'health_tf_lidar_body'
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            t = TransformStamped()
            t.header.stamp = to_stamp(rig.now() - 1.8)
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.rotation.w = 1.0
            broadcaster.sendTransform(t)
            rig.spin(0.05)
        diag = rig.diagnostic(f'tf:{parent}->{child}')
        assert diag is not None and diag.level == DiagnosticStatus.WARN
        assert 'steady (source clock offset?)' in diag.message
    finally:
        stop_rig(rig)


def test_driver_contract_names_topic_type_and_qos():
    """A1: no driver, a wrong type and an incompatible QoS each give a named error."""
    overrides = [
        Parameter('driver.enabled', value=True),
        Parameter('robot.driver.namespace', value='health_driver'),
        Parameter('robot.driver.odom_topic', value=''),
        Parameter('robot.driver.battery_topic', value=''),
    ]
    rig = start_rig('health_driver', overrides=overrides)
    topic = '/health_driver/cmd_vel'

    def says(text):
        diag = rig.diagnostic('driver:cmd_vel')
        return diag is not None and text in diag.message

    try:
        assert rig.spin_until(lambda: says(f'no driver subscribes {topic}'))
        assert rig.diagnostic('driver:cmd_vel').level == DiagnosticStatus.ERROR
        assert rig.diagnostic('driver:odom') is None
        stamped = rig.helper.create_subscription(TwistStamped, topic, lambda _: None, 10)
        assert rig.spin_until(lambda: says('uses geometry_msgs/msg/TwistStamped'))
        rig.helper.destroy_subscription(stamped)
        # the events executor lets go of it on its next spin; a Twist publisher needs it gone
        assert rig.spin_until(lambda: not rig.helper.get_subscriptions_info_by_topic(topic))
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        mux = rig.helper.create_publisher(Twist, topic, best_effort)
        rig.helper.create_subscription(Twist, topic, lambda _: None, 10)
        assert rig.spin_until(lambda: says('QoS incompatible'))
        assert 'publishes best effort' in rig.diagnostic('driver:cmd_vel').message
        rig.helper.destroy_publisher(mux)
        assert rig.spin_until(lambda: says(f'{topic} ok'))
        assert rig.diagnostic('driver:cmd_vel').level == DiagnosticStatus.OK
    finally:
        stop_rig(rig)


def test_invalid_driver_topic_is_named_and_status_still_published():
    """A typo in robot.driver names the topic instead of stopping health/status."""
    overrides = [
        Parameter('driver.enabled', value=True),
        Parameter('robot.driver.namespace', value='health_bad_driver'),
        Parameter('robot.driver.cmd_vel_topic', value='cmd vel'),
        Parameter('robot.driver.odom_topic', value=''),
        Parameter('robot.driver.battery_topic', value=''),
    ]
    rig = start_rig('health_bad_driver', overrides=overrides)
    try:
        assert rig.spin_until(lambda: rig.diagnostic('driver:cmd_vel') is not None)
        diag = rig.diagnostic('driver:cmd_vel')
        assert diag.level == DiagnosticStatus.ERROR
        assert 'cannot read /health_bad_driver/cmd vel' in diag.message
        assert rig.status.last is not None and rig.status.last.level == HealthStatus.ERROR
    finally:
        stop_rig(rig)


def test_endpoint_qos_on_every_distro():
    """Foxy names the policies RMW_QOS_POLICY_*: compare members, not names."""
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    info = SimpleNamespace(node_name='d', node_namespace='/r', topic_type='t', qos_profile=qos)
    assert endpoint(info) == Endpoint('/r/d', 't', reliable=True, transient_local=True)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    info = SimpleNamespace(node_name='d', node_namespace='/', topic_type='t', qos_profile=qos)
    assert endpoint(info) == Endpoint('/d', 't', reliable=False, transient_local=False)


def test_parameters_are_validated_and_live():
    compat.init()
    node = HealthMonitorNode(namespace='/health_params', parameter_overrides=QUIET_SYSTEM)
    try:
        bad = node.set_parameters([Parameter('nodes.expected', value=['no_namespace'])])[0]
        assert not bad.successful and 'fully qualified' in bad.reason
        assert not node.set_parameters([Parameter('sensors.topics', value=['/x:1'])])[0].successful
        assert node.set_parameters([Parameter('sensors.max_age_sec', value=1.5)])[0].successful
        assert node.sensor_check.config.max_age_sec == 1.5
    finally:
        node.destroy_node()
        compat.try_shutdown()


@pytest.mark.parametrize(
    'topics', [None, [''], ['/robot/battery:0.5:0']], ids=['default', 'blank', 'battery-only']
)
def test_default_config_reports_that_no_sensor_is_watched(capfd, topics):
    """No watched sensor that slows the robot (none, or only the battery) warns, never silent."""
    compat.init()
    overrides = list(QUIET_SYSTEM)
    if topics is not None:  # config/health_params.yaml writes [""]
        overrides.append(Parameter('sensors.topics', value=topics))
    node = HealthMonitorNode(namespace='/health_none', parameter_overrides=overrides)
    try:
        lines = capfd.readouterr().err.splitlines()
        assert any('[WARN]' in line and 'no sensor watched' in line for line in lines)
        assert 'sensor:none' in {f.name for f in node.evaluate().findings}
    finally:
        node.destroy_node()
        compat.try_shutdown()


def test_core_states_match_the_messages():
    assert [s.value for s in OdometryState] == [
        OdometryStatus.INITIALIZING,
        OdometryStatus.OK,
        OdometryStatus.DEGRADED,
        OdometryStatus.LOST,
    ]
    assert [s.value for s in LocalizationState] == [
        LocalizationStatus.NONE,
        LocalizationStatus.LOCALIZED,
        LocalizationStatus.UNCERTAIN,
    ]
    assert Field.STALE == ControlStatus.FIELD_STALE and Field.BLIND == ControlStatus.FIELD_BLIND
    assert (HealthStatus.OK, HealthStatus.WARN, HealthStatus.ERROR) == (0, 1, 2)


def test_stamp_from_a_real_serialized_message():
    cloud = PointCloud2(height=1, width=3)
    cloud.header.stamp.sec, cloud.header.stamp.nanosec = 1234, 500_000_000
    cloud.header.frame_id = 'lidar'
    assert cdr_stamp(serialize_message(cloud)) == 1234.5
