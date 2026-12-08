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


def test_lidar_late_or_fresh_through_its_relay_never_the_cloud():
    """Issues keep the LiDAR's name; health subscribes the relay, not the LiDAR topic."""
    rig = start_rig('health_relay', overrides=RELAYED)
    lidar, relay = f'{rig.ns}/lidar', f'{rig.ns}/perception/cloud_preview'
    cloud = rig.helper.create_publisher(PointCloud2, 'lidar', SENSOR)  # published, never taken

    def says(text: str) -> bool:
        diag = rig.diagnostic(f'sensor:{lidar}')
        return diag is not None and diag.message.startswith(text)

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
        assert rig.spin_until(lambda: says(f'{lidar} not seen: {relay} not published'))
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
