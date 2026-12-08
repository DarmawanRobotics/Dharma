"""Sensor topics: rate and header stamp age (H1), clock offset, silence, raw stamps."""

from __future__ import annotations

from dataclasses import replace
import struct

import pytest

from dharma_health.core.checks.base import Level
from dharma_health.core.checks.sensors import SensorCheck
from dharma_health.core.config import DegradationConfig, SensorsConfig
from dharma_health.core.report import aggregate
from dharma_health.core.stamp import cdr_stamp, starts_with_header

GUARDED = DegradationConfig(rules=('sensor:*=0.5',))  # every topic slows: no sensor:none


def check(*topics: str, degradation=GUARDED, **kwargs) -> SensorCheck:
    sensors = SensorCheck(SensorsConfig(topics=topics, **kwargs), None, degradation)
    for topic in sensors.topics:
        sensors.subscribed(topic)
    return sensors


def feed(sensors, topic, hz, seconds, age, start=100.0):
    n = int(hz * seconds)
    for i in range(n):
        sensors.on_message(topic, start + i / hz, age)
    return start + (n - 1) / hz


def test_fresh_10hz_topic_is_ok():
    sensors = check('/lidar:10')
    now = feed(sensors, '/lidar', 10.0, 3.0, age=0.05)
    (issue,) = sensors.run(now)
    assert issue.level is Level.OK and issue.name == 'sensor:/lidar'
    assert abs(issue.values['hz'] - 10.0) < 0.1 and issue.values['age_sec'] == 0.05


def test_10hz_topic_with_2s_old_stamps_warns():
    """H1: the rate alone passed a topic whose data is 2 s late."""
    sensors = check('/lidar:10')
    now = feed(sensors, '/lidar', 10.0, 3.0, age=2.0)
    (issue,) = sensors.run(now)
    assert issue.level is Level.WARN
    assert 'stamps 2.00 s old (max 0.50)' in issue.message


def test_stamps_from_the_future_are_a_clock_offset():
    sensors = check('/lidar:10')
    now = feed(sensors, '/lidar', 10.0, 2.0, age=-1.2)
    (issue,) = sensors.run(now)
    assert issue.level is Level.WARN
    assert '1.20 s in the future (clock offset?)' in issue.message
    small = check('/lidar:10')
    assert small.run(feed(small, '/lidar', 10.0, 2.0, age=-0.05))[0].ok  # within max_future


def test_per_topic_age_limit_and_off():
    sensors = check('/slow:1:5.0', '/any:1:0')
    feed(sensors, '/slow', 2.0, 3.0, age=3.0)
    now = feed(sensors, '/any', 2.0, 3.0, age=100.0)
    assert all(i.ok for i in sensors.run(now))


def test_default_age_limit_is_live():
    sensors = check('/a:1')
    now = feed(sensors, '/a', 2.0, 3.0, age=0.8)
    assert not sensors.run(now)[0].ok
    sensors.configure(replace(sensors.config, max_age_sec=1.0))
    assert sensors.run(now)[0].ok


def test_slow_and_silent_topics():
    sensors = check('/lidar:10')
    now = feed(sensors, '/lidar', 5.0, 3.0, age=None)
    (issue,) = sensors.run(now)
    assert issue.level is Level.WARN and 'Hz (min 10.0)' in issue.message
    assert 'age_sec' not in issue.values  # no header: no age
    assert sensors.run(now + 10.0)[0].values['hz'] == 0.0


def test_unpublished_and_single_message_topics():
    """Empty window: no division by zero, a single message is 0 Hz."""
    sensors = SensorCheck(SensorsConfig(topics=('/a:5', '/b:5')), None, GUARDED)
    sensors.subscribed('/b')
    sensors.on_message('/b', 10.0)
    a, b = sensors.run(10.0)
    assert a.level is Level.WARN and a.message == '/a not published'
    assert b.level is Level.WARN and b.values['hz'] == 0.0


@pytest.mark.parametrize(
    'degradation',
    [
        DegradationConfig(),
        DegradationConfig(rules=('sensor:*=0.5',)),
        DegradationConfig(rules=('*=0.5',)),
        DegradationConfig(warn_scale=0.5),
    ],
    ids=['defaults', 'sensor-wildcard', 'wildcard', 'warn_scale'],
)
def test_no_watched_sensor_warns_without_slowing_down(degradation):
    """An empty sensors.topics is named in health/status, but no rule or warn_scale slows it."""
    (issue,) = SensorCheck(SensorsConfig(topics=()), None, degradation).run(10.0)
    assert issue.level is Level.WARN and issue.name == 'sensor:none'
    assert 'sensors.topics' in issue.message
    assert aggregate([issue], degradation).speed_scale == 1.0


def test_watched_topics_without_a_slowing_rule_still_warn():
    """The bringup's battery entry alone is no sensor the speed depends on: sensor:none."""
    sensors = check('/robot/battery:0.5:0', degradation=DegradationConfig())
    names = {f.name for f in sensors.run(10.0)}
    assert names == {'sensor:/robot/battery', 'sensor:none'}
    (none,) = [f for f in sensors.run(10.0) if f.name == 'sensor:none']
    assert none.level is Level.WARN and 'degradation.rules' in none.message


def test_a_watched_topic_with_a_slowing_rule_ends_the_warning():
    """A sensor:<topic> rule below 1, or warn_scale below 1, guards the speed: no sensor:none."""
    topics = SensorsConfig(topics=('/robot/battery:0.5:0', '/lidar:5'))
    ruled = DegradationConfig(rules=('sensor:/lidar=0.5',))
    assert 'sensor:none' not in {f.name for f in SensorCheck(topics, None, ruled).run(10.0)}
    harmless = DegradationConfig(rules=('sensor:/lidar=1.0',))
    assert 'sensor:none' in {f.name for f in SensorCheck(topics, None, harmless).run(10.0)}
    sensors = SensorCheck(topics, None, harmless)
    sensors.configure(topics, DegradationConfig(rules=(), warn_scale=0.5))  # live change
    assert 'sensor:none' not in {f.name for f in sensors.run(10.0)}


def test_rate_tolerance():
    sensors = check('/a:10', rate_tolerance=0.8)
    now = feed(sensors, '/a', 8.5, 3.0, age=0.0)
    assert sensors.run(now)[0].ok


def test_cdr_stamp_both_byte_orders():
    le = b'\x00\x01\x00\x00' + struct.pack('<iI', 1700000000, 250_000_000) + b'\x05\x00\x00\x00'
    be = b'\x00\x00\x00\x00' + struct.pack('>iI', 12, 500_000_000)
    assert abs(cdr_stamp(le) - 1700000000.25) < 1e-6
    assert cdr_stamp(be) == 12.5
    assert cdr_stamp(b'\x00\x01\x00\x00\x01') is None  # too short
    assert cdr_stamp(b'\x00\x03\x00\x00' + bytes(8)) is None  # parameter list: not plain
    bad_ns = b'\x00\x01\x00\x00' + struct.pack('<iI', 1, 2_000_000_000)
    assert cdr_stamp(bad_ns) is None


def test_header_detection():
    assert starts_with_header({'header': 'std_msgs/Header', 'height': 'uint32'})
    assert not starts_with_header({'data': 'string'})
    assert not starts_with_header({})


def test_published_topic_without_its_type_installed():
    sensors = SensorCheck(SensorsConfig(topics=('/livox/lidar:5',)), None, GUARDED)
    sensors.unavailable('/livox/lidar', 'type livox_ros_driver2/msg/CustomMsg not installed')
    (issue,) = sensors.run(0.0)
    assert issue.level is Level.WARN
    assert issue.message == (
        '/livox/lidar not subscribed: type livox_ros_driver2/msg/CustomMsg not installed'
    )


def test_topics_are_resolved():
    sensors = SensorCheck(SensorsConfig(topics=('cloud:5',)), lambda t: f'/ns/{t}')
    assert list(sensors.topics) == ['/ns/cloud']
    assert sensors.run(0.0)[0].name == 'sensor:/ns/cloud'


def test_a_relay_stands_for_its_topic_and_keeps_its_name():
    """The LiDAR read through perception's thin copy: issues still name the LiDAR."""
    relay = '/perception/cloud_preview'
    config = SensorsConfig(topics=('/LIDAR/POINTS:5',), relays=(f'/LIDAR/POINTS={relay}',))
    sensors = SensorCheck(config, None, GUARDED)
    assert sensors.source('/LIDAR/POINTS') == relay
    (issue,) = sensors.run(100.0)
    assert issue.message == f'/LIDAR/POINTS not seen: {relay} not published'
    assert issue.values['via'] == relay and issue.level is Level.WARN
    sensors.subscribed('/LIDAR/POINTS')
    (issue,) = sensors.run(feed(sensors, '/LIDAR/POINTS', 10.0, 3.0, age=0.6))
    assert issue.name == 'sensor:/LIDAR/POINTS' and issue.level is Level.WARN
    assert issue.message == '/LIDAR/POINTS stamps 0.60 s old (max 0.50)'
    (issue,) = sensors.run(feed(sensors, '/LIDAR/POINTS', 10.0, 3.0, age=0.05, start=200.0))
    assert issue.ok and issue.message == '/LIDAR/POINTS 10.0 Hz' and issue.values['via'] == relay


def test_relays_are_resolved_and_unknown_or_own_ones_ignored():
    def resolve(topic):
        return topic if topic.startswith('/') else f'/ns/{topic}'

    relays = ('lidar=perception/cloud_preview', '/odom=/odom', '/gps=fix', '/ns/lidar=/other')
    sensors = SensorCheck(SensorsConfig(topics=('lidar:5', '/odom:40'), relays=relays), resolve)
    assert sensors.relays == {'/ns/lidar': '/ns/perception/cloud_preview'}  # the first entry
    assert sensors.source('/odom') == '/odom'  # its own relay: the topic itself
    assert sensors.stray == ['/gps']


def test_a_relayed_topic_without_a_publisher_is_not_published_and_a_slow_relay_is_named():
    """The relay's own publisher is no LiDAR; a published LiDAR's low rate names the relay."""
    relay = '/perception/cloud_preview'
    config = SensorsConfig(topics=('/LIDAR/POINTS:5',), relays=(f'/LIDAR/POINTS={relay}',))
    sensors = SensorCheck(config, None, GUARDED)
    sensors.published('/LIDAR/POINTS', False)
    (issue,) = sensors.run(100.0)  # neither the LiDAR nor its relay: the LiDAR is named
    assert issue.message == '/LIDAR/POINTS not published' and issue.values['via'] == relay
    sensors.subscribed('/LIDAR/POINTS')  # the relay is in the graph (perception runs), silent
    (issue,) = sensors.run(100.0)
    assert issue.level is Level.WARN and issue.message == '/LIDAR/POINTS not published'
    sensors.published('/LIDAR/POINTS', True)  # clouds perception does not read (or none sent)
    (issue,) = sensors.run(100.0)
    assert issue.level is Level.WARN and issue.values['hz'] == 0.0
    assert issue.message == f'/LIDAR/POINTS 0.0 Hz on {relay} (min 5.0)'
    (issue,) = sensors.run(feed(sensors, '/LIDAR/POINTS', 3.0, 3.0, age=0.05))
    assert issue.message == f'/LIDAR/POINTS 3.0 Hz on {relay} (min 5.0)'
    sensors.published('/LIDAR/POINTS', False)  # the relay comes in time: no warning
    assert sensors.run(feed(sensors, '/LIDAR/POINTS', 10.0, 3.0, age=0.05, start=200.0))[0].ok
