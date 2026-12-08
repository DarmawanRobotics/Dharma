#!/usr/bin/env python3
"""Check a running robot driver against the driver contract: exit 0 when it holds, else 1."""

# scripts/check_driver.py --namespace <ns> [--timeout S] [--no-motion-check]
# On the running robot, with ROS sourced. Checks what docs/guide/Driver-Contract.md asks of a
# driver: every required topic present with its type and at its minimum rate, the diagnostics
# status <ns>/driver with its keys, the Trigger services, and cmd_timeout honoured. The last
# check publishes exactly one zero Twist on cmd_vel and then only listens: it never sends a
# non-zero command, so the robot is not moved. --no-motion-check skips it (nothing published).
# The rate, the diagnostics keys and the table are plain Python (no ROS) for the unit tests.
# Python 3.8, rclpy.

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import sys
import time

PASS, FAIL, SKIP, WARN = 'PASS', 'FAIL', 'SKIP', 'WARN'
RATE_TOLERANCE = 0.9  # a measured rate counts down to 90 % of the minimum (receive jitter)
DIAGNOSTIC_KEYS = ('connected', 'control', 'mode', 'faults')
INFO_KEYS = ('model', 'firmware')  # in the contract; missing ones are a warning
TRIGGER = 'std_srvs/srv/Trigger'
REQUIRED_SERVICES = ('stand_up', 'sit_down', 'emergency_stop', 'control_right')
CHARGE_SERVICES = ('dock', 'undock')
CMD_TIMEOUT = 0.5  # the contract's default cmd_timeout, s
AT_REST = 0.05  # m/s and rad/s: odom twist below this counts as standing still


@dataclass(frozen=True)
class Topic:
    """One topic of the contract."""

    name: str
    type: str
    required: bool  # False: checked only when the driver publishes it
    min_hz: float  # 0: no rate checked


TOPICS = (
    Topic('cmd_vel', 'geometry_msgs/msg/Twist', True, 0.0),
    Topic('odom', 'nav_msgs/msg/Odometry', True, 20.0),
    Topic('imu', 'sensor_msgs/msg/Imu', False, 50.0),
    Topic('battery', 'sensor_msgs/msg/BatteryState', True, 1.0),
    Topic('joint_states', 'sensor_msgs/msg/JointState', False, 0.0),
    Topic('diagnostics', 'diagnostic_msgs/msg/DiagnosticArray', True, 1.0),
    Topic('charge_state', 'std_msgs/msg/String', False, 0.0),
)
PUBLISHED = tuple(t for t in TOPICS if t.name != 'cmd_vel')


@dataclass(frozen=True)
class Result:
    """One row of the result table."""

    check: str
    status: str
    detail: str = ''


def normalize_namespace(namespace: str) -> str:
    """Return the namespace as '/a/b' ('' for the root namespace)."""
    parts = [p for p in namespace.split('/') if p]
    return '/' + '/'.join(parts) if parts else ''


def full_name(namespace: str, name: str) -> str:
    """Return the absolute name of a contract name below namespace."""
    return f'{normalize_namespace(namespace)}/{name}'


def measured_rate(times) -> float | None:
    """Return the rate of receive times in Hz, None with fewer than two or no time span."""
    times = sorted(times)
    if len(times) < 2 or times[-1] <= times[0]:
        return None
    return (len(times) - 1) / (times[-1] - times[0])


def evaluate_rate(name: str, times, min_hz: float) -> Result:
    """Return the rate check of one topic from its receive times."""
    check = f'{name} rate'
    rate = measured_rate(times)
    if rate is None:
        return Result(check, FAIL, f'{len(times)} message(s), need >= {min_hz:g} Hz')
    status = PASS if rate >= min_hz * RATE_TOLERANCE else FAIL
    return Result(check, status, f'{rate:.1f} Hz (min {min_hz:g})')


def evaluate_type(check: str, types, expected: str, required: bool) -> Result:
    """Return the presence and type check of one topic or service from the graph's types."""
    if not types:
        return Result(check, FAIL if required else SKIP, 'missing' if required else 'absent')
    if list(types) != [expected]:
        return Result(check, FAIL, f'{", ".join(types)}, need {expected}')
    return Result(check, PASS, expected)


def driver_status_name(namespace: str) -> str:
    """Return the diagnostics status name of the driver: '<ns>/driver' without a leading /."""
    return full_name(namespace, 'driver').lstrip('/')


def evaluate_diagnostics(namespace: str, statuses) -> list[Result]:
    """Check the driver status among statuses, each a (name, {key: value}) pair."""
    want = driver_status_name(namespace)
    found = [values for name, values in statuses if name.lstrip('/') == want]
    if not found:
        return [Result('diagnostics status', FAIL, f'no status named {want}')]
    values = found[-1]
    results = [Result('diagnostics status', PASS, want)]
    missing = [k for k in DIAGNOSTIC_KEYS if k not in values]
    if missing:
        results.append(Result('diagnostics keys', FAIL, 'missing ' + ', '.join(missing)))
    else:
        results.append(Result('diagnostics keys', PASS, ', '.join(DIAGNOSTIC_KEYS)))
    info = [k for k in INFO_KEYS if k not in values]
    if info:
        results.append(Result('diagnostics info', WARN, 'missing ' + ', '.join(info)))
    return results


def evaluate_rest(speeds, timeout: float) -> Result:
    """Check that the robot is at rest after one zero command; speeds are odom twist norms."""
    check = 'cmd_timeout'
    if not speeds:
        return Result(check, FAIL, f'no odom within {timeout:g} s after the zero command')
    fastest = max(speeds)
    if fastest > AT_REST:
        return Result(check, FAIL, f'still moving {fastest:.2f} after one zero command')
    return Result(check, PASS, f'at rest (max {fastest:.2f}) after one zero Twist')


def table(results) -> str:
    """Return the results as a plain text table."""
    rows = [('check', 'result', 'detail')] + [(r.check, r.status, r.detail) for r in results]
    widths = [max(len(row[i]) for row in rows) for i in range(2)]
    lines = [f'{c:<{widths[0]}}  {s:<{widths[1]}}  {d}'.rstrip() for c, s, d in rows]
    lines.insert(1, '-' * max(len(line) for line in lines))
    return '\n'.join(lines)


def failed(results) -> bool:
    """Return True when any result failed."""
    return any(r.status == FAIL for r in results)


def service_checks(namespace: str, services: dict, charging: bool) -> list[Result]:
    """Check the Trigger services; services maps an absolute name to its types."""
    names = list(REQUIRED_SERVICES) + (list(CHARGE_SERVICES) if charging else [])
    return [
        evaluate_type(f'{name} service', services.get(full_name(namespace, name)), TRIGGER, True)
        for name in names
    ]


class Probe:
    """The ROS side: graph queries, rate sampling and the one zero command."""

    def __init__(self, namespace: str):
        import rclpy

        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('check_driver')
        self.namespace = namespace
        self.times: dict[str, list[float]] = {}
        self.statuses: list = []
        self.speeds: list[float] = []
        self.listen_speed = False

    def close(self):
        """Destroy the node and shut rclpy down."""
        self.node.destroy_node()
        self.rclpy.shutdown()

    def spin(self, seconds: float):
        """Spin the node for seconds."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)

    def graph(self, seconds: float) -> tuple[dict, dict]:
        """Return (topics, services) as {name: [types]}, once discovery found the driver.

        Waits 1 s, then up to seconds more until every required name of the driver is seen.
        """
        want = [full_name(self.namespace, t.name) for t in TOPICS if t.required]
        want += [full_name(self.namespace, name) for name in REQUIRED_SERVICES]
        self.spin(1.0)
        end = time.monotonic() + seconds
        while True:
            topics = dict(self.node.get_topic_names_and_types())
            services = dict(self.node.get_service_names_and_types())
            if all(n in topics or n in services for n in want) or time.monotonic() > end:
                return topics, services
            self.spin(0.2)

    def sample(self, topics, seconds: float):
        """Subscribe to topics (Topic, message class) and record receive times for seconds."""
        from rclpy.qos import qos_profile_sensor_data

        for topic, msg_type in topics:
            self.times[topic.name] = []
            self.node.create_subscription(
                msg_type,
                full_name(self.namespace, topic.name),
                self.receiver(topic.name),
                qos_profile_sensor_data,
            )
        self.spin(seconds)

    def receiver(self, name: str):
        """Return the callback that records a message of topic name."""

        def receive(msg):
            self.times[name].append(time.monotonic())
            if name == 'diagnostics':
                for status in msg.status:
                    values = {kv.key: kv.value for kv in status.values}
                    self.statuses.append((status.name, values))
            elif name == 'odom' and self.listen_speed:
                t = msg.twist.twist
                self.speeds.append(
                    max(math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)),
                )

        return receive

    def zero_command(self, timeout: float) -> Result:
        """Publish one zero Twist on cmd_vel and check that odom shows the robot at rest."""
        from geometry_msgs.msg import Twist

        topic = full_name(self.namespace, 'cmd_vel')
        others = self.node.count_publishers(topic)
        if others:  # the stack (control_mux_node) or a teleop is commanding: do not interfere
            return Result(
                'cmd_timeout', SKIP, f'{others} publisher(s) on {topic}: stop them first'
            )
        pub = self.node.create_publisher(Twist, topic, 10)
        end = time.monotonic() + timeout
        while pub.get_subscription_count() == 0 and time.monotonic() < end:
            self.spin(0.1)
        if pub.get_subscription_count() == 0:
            return Result('cmd_timeout', FAIL, f'nothing subscribes {topic}')
        pub.publish(Twist())  # all zero: the only command this script ever sends
        self.spin(CMD_TIMEOUT + 0.5)  # past the driver's cmd_timeout
        self.listen_speed = True
        self.spin(1.0)
        return evaluate_rest(self.speeds, CMD_TIMEOUT + 1.5)


def message_class(type_name: str):
    """Import the message class of 'pkg/msg/Name'."""
    import importlib

    package, _, name = type_name.split('/')
    return getattr(importlib.import_module(f'{package}.msg'), name)


def run(namespace: str, timeout: float, motion_check: bool) -> list[Result]:
    """Run every check on the live graph and return the results."""
    probe = Probe(namespace)
    try:
        topics, services = probe.graph(timeout)
        results = []
        sampled = []
        for topic in TOPICS:
            types = topics.get(full_name(namespace, topic.name))
            result = evaluate_type(f'{topic.name} type', types, topic.type, topic.required)
            results.append(result)
            if result.status == PASS and topic in PUBLISHED and topic.min_hz > 0:
                sampled.append((topic, message_class(topic.type)))
        probe.sample(sampled, timeout)
        results += [evaluate_rate(t.name, probe.times[t.name], t.min_hz) for t, _ in sampled]
        if any(t.name == 'diagnostics' for t, _ in sampled):
            results += evaluate_diagnostics(namespace, probe.statuses)
        charging = bool(topics.get(full_name(namespace, 'charge_state')))
        results += service_checks(namespace, services, charging)
        if not motion_check:
            results.append(Result('cmd_timeout', SKIP, '--no-motion-check'))
        elif not any(t.name == 'odom' for t, _ in sampled):
            results.append(Result('cmd_timeout', SKIP, 'no odom to watch'))
        else:
            results.append(probe.zero_command(timeout))
        return results
    finally:
        probe.close()


def main(argv=None) -> int:
    """Check the driver below --namespace; print the table, return 0 or 1."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', required=True, help='the driver namespace, e.g. robot')
    parser.add_argument(
        '--timeout', type=float, default=5.0, help='discovery wait and rate sampling time, s'
    )
    parser.add_argument(
        '--no-motion-check',
        action='store_true',
        help='skip the cmd_timeout check (publish nothing on cmd_vel)',
    )
    args = parser.parse_args(argv)
    try:
        import rclpy  # noqa: F401
    except ImportError:
        print('check_driver: rclpy not found, source ROS first', file=sys.stderr)
        return 1
    results = run(args.namespace, args.timeout, not args.no_motion_check)
    print(table(results))
    bad = failed(results)
    print(f'\n{normalize_namespace(args.namespace) or "/"}: ' + ('FAIL' if bad else 'PASS'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
