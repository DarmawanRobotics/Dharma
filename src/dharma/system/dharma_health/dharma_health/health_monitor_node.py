"""health_monitor_node: one typed health signal (health/status) and diagnostics for the robot."""

from __future__ import annotations

import math
import time

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rosidl_runtime_py.utilities import get_message

from dharma_health.core.checks import Check, Issue, Level, registry
from dharma_health.core.checks.clock import ClockCheck
from dharma_health.core.checks.driver import DriverCheck, contracts
from dharma_health.core.checks.nodes import NodesCheck
from dharma_health.core.checks.odometry import (
    OdometryCheck,
    UnwatchedOdometryCheck,
    odometry_topic,
    unwatched_gaps,
)
from dharma_health.core.checks.scan import SafetyScanCheck
from dharma_health.core.checks.sensors import SensorCheck
from dharma_health.core.checks.state import StateCheck
from dharma_health.core.checks.system import SystemCheck
from dharma_health.core.checks.tf import TfCheck
from dharma_health.core.config import HealthConfig
from dharma_health.core.report import Report, aggregate
from dharma_health.core.stamp import cdr_stamp, starts_with_header
from dharma_health.utils.convert import (
    control_input,
    diagnostic_array,
    endpoint,
    health_status,
    localization_input,
    odometry_input,
)
from dharma_interfaces.msg import (
    ControlStatus,
    HealthStatus,
    LocalizationStatus,
    OdometryStatus,
    SectorScan,
)
from dharma_utils.ros import LATCHED, SENSOR, DharmaNode, compat, run


class HealthMonitorNode(DharmaNode):
    """health/status (HealthStatus, latched) and diagnostics from topics, states, TF, computer."""

    def __init__(self, **kwargs):
        super().__init__('health_monitor_node', **kwargs)
        self.config = self.declare_config(HealthConfig)
        self.robot = self.declare_robot()
        c = self.config.value
        self._create_checks(c)
        self.config.on_change(self.reconfigure)
        self.raw_subscriptions: dict[str, object] = {}
        self.last_report: Report | None = None

        self.status_pub = self.latched(HealthStatus, 'health/status')
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self._subscribe_states()
        self.every(c.sensors.discover_period_sec, self.discover, steady=True)
        self.every(c.period_sec, self.publish_report, steady=True)
        self.discover()
        self.log.info(
            'watching',
            topics=len(self.sensor_check.topics),
            odometry=self.odometry_check.topic if self.odometry_check else 'off',
            nodes=len(c.nodes.expected),
            tf=c.tf.enabled,
            ntp=c.clock.enabled,
        )
        unwatched = self.sensor_check.unwatched()
        if unwatched:
            self.log.warning(unwatched)
        for topic, relay in self.sensor_check.relays.items():
            self.log.info('watching through a relay', topic=topic, relay=relay)
        if self.sensor_check.stray:
            stray = ','.join(self.sensor_check.stray)
            self.log.warning('sensors.relays of unwatched topics ignored', topics=stray)
        if self.unwatched_check is not None:
            self.log.warning(self.unwatched_check.message)

    def _create_checks(self, c: HealthConfig) -> None:
        """Create the checks of the configuration; the start-up grace counts from now."""
        grace_until = time.monotonic() + c.startup_grace_sec
        self.sensor_check = SensorCheck(c.sensors, self._resolve, c.degradation)
        self.system_check = SystemCheck(c.system)
        self.node_check = NodesCheck(c.nodes, grace_until)
        self.state_check = StateCheck(c.state)
        self.scan_check = None
        if c.state.safety_scan_topic:
            self.scan_check = SafetyScanCheck(
                c.state.safety_scan_topic, c.state.scan_timeout_sec, grace_until
            )
        self.odometry_check = self._odometry_check(grace_until)
        self.unwatched_check = None
        topic = self.odometry_check.topic if self.odometry_check else ''
        gaps = unwatched_gaps(topic, self.robot.odometry.rate_hz)
        if not self.robot.odometry.watch and gaps:  # the robot file's opt-out, really unwatched
            self.unwatched_check = UnwatchedOdometryCheck(gaps)
        self.tf_check = TfCheck(c.tf, self._chain()) if c.tf.enabled else None
        self.clock_check = ClockCheck(c.clock) if c.clock.enabled else None
        self.driver_check = None
        if c.driver.enabled:
            self.driver_check = DriverCheck(contracts(self.robot.driver), grace_until)
        self.extra_checks: list[Check] = [registry.create(name) for name in c.extra_checks]

    def _odometry_check(self, grace_until: float) -> OdometryCheck | None:
        c = self.config.value.odometry
        r = self.robot
        topic = odometry_topic(r.odometry.topic, c.topic, r.driver.topic('odom'))
        if not c.enabled or not topic:
            return None
        return OdometryCheck(c, self._resolve(topic), grace_until)

    def _chain(self) -> tuple[str, str]:
        frames = self.robot.frames
        return frames.odom, frames.base

    def _chain_age(self) -> float:
        """Return the age of the odom->base transform: inf without one, 0 for static frames."""
        result = self.tf.lookup(*self._chain())
        if result is None:
            return math.inf
        return result.age if result.stamp > 0.0 else 0.0  # static transforms carry no stamp

    def _resolve(self, topic: str) -> str:
        """Return the fully qualified name of a watched topic as this node sees it."""
        return compat.resolve_topic_name(self, topic)

    def _subscribe_states(self):
        c = self.config.state
        mono = time.monotonic
        handlers = (
            (OdometryStatus, c.odometry_topic, self.state_check.on_odometry, odometry_input),
            (
                LocalizationStatus,
                c.localization_topic,
                self.state_check.on_localization,
                localization_input,
            ),
            (ControlStatus, c.control_topic, self.state_check.on_control, control_input),
        )
        for msg_type, topic, handler, convert in handlers:
            if topic:
                self.create_subscription(
                    msg_type, topic, lambda m, h=handler, f=convert: h(mono(), f(m)), LATCHED
                )
        if self.odometry_check is not None:
            on_odometry = self.odometry_check.on_odometry
            topic = self.odometry_check.topic
            self.create_subscription(Odometry, topic, lambda _: on_odometry(mono()), SENSOR)
        if self.scan_check is not None:
            self.create_subscription(
                SectorScan,
                c.safety_scan_topic,
                lambda m: self.scan_check.on_scan(mono(), m.ranges),
                SENSOR,
            )

    def reconfigure(self, _old: HealthConfig, new: HealthConfig):
        """Apply live parameter changes to the checks."""
        self.sensor_check.configure(new.sensors, new.degradation)
        self.system_check.configure(new.system)
        self.node_check.configure(new.nodes)
        self.state_check.configure(new.state)
        if self.odometry_check is not None:
            self.odometry_check.configure(new.odometry)
        if self.scan_check is not None:
            self.scan_check.configure(new.state.scan_timeout_sec)
        if self.tf_check is not None:
            self.tf_check.configure(new.tf)
        if self.clock_check is not None:
            self.clock_check.configure(new.clock)

    def discover(self):
        """Subscribe (raw, no deserialisation) to watched topics, or relays, once published."""
        types = dict(self.get_topic_names_and_types())
        for topic in self.sensor_check.topics:
            source = self.sensor_check.source(topic)  # a relay stands for a heavy topic
            if source != topic:  # whether the heavy topic has a publisher: the graph, no data
                self.sensor_check.published(topic, self.count_publishers(topic) > 0)
            if topic in self.raw_subscriptions or source not in types:
                continue
            type_name = types[source][0]
            try:
                msg_type = get_message(type_name)
            except (AttributeError, ModuleNotFoundError, ValueError):
                self.sensor_check.unavailable(topic, f'type {type_name} not installed')
                self.log.warning('cannot subscribe', topic=source, type=type_name, once=True)
                continue
            header = starts_with_header(msg_type.get_fields_and_field_types())
            self.raw_subscriptions[topic] = self.create_subscription(
                msg_type,
                source,
                lambda data, t=topic, h=header: self._on_raw(t, data, h),
                SENSOR,
                raw=True,
            )
            self.sensor_check.subscribed(topic)

    def _on_raw(self, topic: str, data: bytes, header: bool):
        age = None
        if header:
            stamp = cdr_stamp(data)
            if stamp is not None:
                age = self.now_sec() - stamp
        self.sensor_check.on_message(topic, time.monotonic(), age)

    def _observe(self):
        """Feed the inputs that are polled rather than subscribed."""
        if self.config.nodes.expected:
            self.node_check.update(self.get_node_names_and_namespaces())
        if self.tf_check is not None:
            self.tf_check.chain = self._chain()
            self.tf_check.observe(self.now_sec(), self.tf.edge_ages(), self._chain_age())
        if self.driver_check is not None:
            self._observe_driver(self.driver_check)

    def _observe_driver(self, check: DriverCheck):
        """Feed the endpoints of every driver topic and the topics of the graph."""
        for item in check.items:
            try:
                publishers = self.get_publishers_info_by_topic(item.topic)
                subscriptions = self.get_subscriptions_info_by_topic(item.topic)
            except Exception as error:  # an invalid name raises, the type differs by distro
                check.unreadable(item.topic, str(error))
                continue
            check.observe(item.topic, map(endpoint, publishers), map(endpoint, subscriptions))
        check.topics(dict(self.get_topic_names_and_types()))

    def _checks(self) -> list[Check]:
        checks = [self.sensor_check, self.system_check, self.node_check, self.state_check]
        optional = [
            self.scan_check,
            self.odometry_check,
            self.unwatched_check,
            self.tf_check,
            self.clock_check,
            self.driver_check,
        ]
        return checks + [c for c in optional if c is not None] + self.extra_checks

    def evaluate(self) -> Report:
        """Run every check; a failing check is reported, never silently skipped."""
        self._observe()
        now = time.monotonic()
        findings: list[Issue] = []
        for check in self._checks():
            try:
                findings += check.run(now)
            except Exception as error:
                name = type(check).__name__
                self.log.exception('check failed', check=name, throttle=10.0)
                findings.append(Issue(Level.WARN, f'check:{name}', f'{name} failed: {error}'))
        return aggregate(findings, self.config.degradation)

    def publish_report(self):
        """Publish health/status and diagnostics, log changes of the level or the issues."""
        report = self.evaluate()
        stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(health_status(report, stamp))
        prefix = self.config.diagnostics_prefix
        self.diagnostics_pub.publish(diagnostic_array(report, prefix, stamp))
        self._log_changes(report)
        self.last_report = report

    def _log_changes(self, report: Report):
        last = self.last_report
        same = last is not None and last.level is report.level
        if same and issue_names(report) == issue_names(last):
            return
        fields = {'level': report.level.name, 'speed_scale': report.speed_scale}
        if report.level is Level.OK:
            self.log.info('health ok', **fields)
        elif report.level is Level.WARN:
            self.log.warning('health degraded', issues='; '.join(report.lines()), **fields)
        else:
            self.log.error('health error', issues='; '.join(report.lines()), **fields)


def issue_names(report: Report) -> set[str]:
    """Return the names of the issues of a report."""
    return {i.name for i in report.issues}


def main(args=None):
    """Run the health monitor."""
    run(HealthMonitorNode, args=args, events=True)


if __name__ == '__main__':
    main()
