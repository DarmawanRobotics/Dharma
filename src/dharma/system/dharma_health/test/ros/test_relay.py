"""A LiDAR watched through perception/cloud_preview: the cloud itself is never subscribed."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticStatus
from health_rig import start_rig, stop_rig
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2

from dharma_interfaces.msg import HealthStatus, SectorScan
from dharma_utils.ros import SENSOR
from dharma_utils.ros.time import to_stamp

RELAYED = [
    Parameter('sensors.topics', value=['lidar:5.0']),
    Parameter('sensors.relays', value=['lidar=perception/cloud_preview']),
]


def message(rig, topic: str) -> str:
    """Return the newest diagnostic message of sensor:<topic> ('' before the first)."""
    diag = rig.diagnostic(f'sensor:{topic}')
    return diag.message if diag is not None else ''


def test_lidar_late_or_fresh_through_its_relay_never_the_cloud():
    """Issues keep the LiDAR's name; health subscribes the relay, not the LiDAR topic."""
    rig = start_rig('health_relay', overrides=RELAYED)
    lidar, relay = f'{rig.ns}/lidar', f'{rig.ns}/perception/cloud_preview'
    cloud = rig.helper.create_publisher(PointCloud2, 'lidar', SENSOR)  # published, never taken

    def feed(preview, seconds: float, age: float):
        """Relay messages stamped age seconds ago at 10 Hz, clouds, clear scans and states."""
        for _ in range(round(seconds * 10)):
            rig.publish_states()
            msg = PointCloud2()
            msg.header.stamp = to_stamp(rig.now() - age)
            preview.publish(msg)
            cloud.publish(PointCloud2())
            rig.scan.publish(SectorScan(angle_increment=0.1, range_max=10.0, ranges=[5.0] * 8))
            rig.spin(0.1)

    try:
        rig.publish_states()
        unseen = f'{lidar} not seen: {relay} not published'
        assert rig.spin_until(lambda: message(rig, lidar) == unseen)
        diag = rig.diagnostic(f'sensor:{lidar}')
        assert {kv.key: kv.value for kv in diag.values}['via'] == relay
        preview = rig.helper.create_publisher(PointCloud2, 'perception/cloud_preview', SENSOR)
        assert rig.spin_until(lambda: rig.helper.count_subscribers(relay) == 1)
        feed(preview, 2.0, age=2.0)
        status = rig.status.last
        assert status.level == HealthStatus.WARN and abs(status.speed_scale - 0.5) < 1e-6
        assert any(line.startswith(f'{lidar} stamps 2.') for line in status.issues), status
        feed(preview, 1.0, age=0.01)
        assert rig.diagnostic(f'sensor:{lidar}').level == DiagnosticStatus.OK
        assert rig.status.last.level == HealthStatus.OK, rig.status.last.issues
        assert rig.helper.count_subscribers(lidar) == 0  # the cloud is never taken
    finally:
        stop_rig(rig)


def test_a_dead_lidar_is_not_published_and_a_silent_relay_of_a_live_one_is_named():
    """Perception's preview is no LiDAR: no LiDAR publisher reads as before, else the relay."""
    rig = start_rig('health_relay_dead', overrides=RELAYED)
    lidar, relay = f'{rig.ns}/lidar', f'{rig.ns}/perception/cloud_preview'
    # lidar_sector_node: it subscribes the LiDAR and creates its preview publisher at start
    rig.helper.create_subscription(PointCloud2, 'lidar', lambda _: None, SENSOR)
    rig.helper.create_publisher(PointCloud2, 'perception/cloud_preview', SENSOR)
    try:
        rig.publish_states()
        assert rig.spin_until(lambda: rig.helper.count_subscribers(relay) == 1)
        assert rig.spin_until(lambda: message(rig, lidar) == f'{lidar} not published')
        assert rig.diagnostic(f'sensor:{lidar}').level == DiagnosticStatus.WARN
        cloud = rig.helper.create_publisher(PointCloud2, 'lidar', SENSOR)  # perception reads none
        silent = f'{lidar} 0.0 Hz on {relay} (min 5.0)'
        assert rig.spin_until(lambda: message(rig, lidar) == silent)
        rig.helper.destroy_publisher(cloud)  # the LiDAR driver ends
        assert rig.spin_until(lambda: message(rig, lidar) == f'{lidar} not published')
        assert rig.helper.count_subscribers(lidar) == 1  # perception's, never health's
    finally:
        stop_rig(rig)
