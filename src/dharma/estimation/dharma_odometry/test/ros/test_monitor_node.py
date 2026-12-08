"""In-process test of odometry_monitor_node: typed status, restart event, turn in place, trip."""

from __future__ import annotations

import json
import math
import time

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from dharma_interfaces.msg import OdometryStatus, TripStatus
from dharma_odometry.odometry_monitor_node import OdometryMonitorNode
from dharma_utils.ros import LATCHED, SENSOR, compat
from dharma_utils.ros.tf import TfPublisher
from dharma_utils.testing import Collector


class Rig:
    """The monitor, a helper node publishing /Odometry and collecting the outputs."""

    def __init__(self, name: str, trip_file: str = '', extra: tuple = ()):
        self.node = OdometryMonitorNode(
            parameter_overrides=[
                Parameter('odom_topic', value='/Odometry'),
                Parameter('imu_topic', value=''),
                Parameter('restart.at_origin', value=True),  # FAST-LIO's rule
                Parameter('leg_odom_topic', value=f'/{name}/leg_odom'),
                Parameter('robot.limits.max_vx', value=1.0),
                Parameter('trip.file', value=trip_file),  # never the real ~/.dharma
                *extra,
            ]
        )
        self.helper = rclpy.create_node(f'{name}_helper')
        self.status = Collector(self.helper, OdometryStatus, 'odometry/status', LATCHED)
        self.trip = Collector(self.helper, TripStatus, 'odometry/trip', LATCHED)
        self.restarts = Collector(self.helper, Empty, 'odometry/restarted', 10)
        self.pub = self.helper.create_publisher(Odometry, '/Odometry', 10)
        self.executor = compat.make_executor(1, events=True)  # as main() runs it
        self.executor.add_node(self.node)
        self.executor.add_node(self.helper)
        self.t = 1000.0

    def spin(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.005)

    def spin_until(self, condition, timeout: float = 2.0) -> bool:
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.005)
        return bool(condition())

    def wait_matched(self):
        end = time.monotonic() + 5.0
        while time.monotonic() < end and not (
            self.pub.get_subscription_count() and self.node.restart_pub.get_subscription_count()
        ):
            self.spin(0.05)

    def odom(self, x: float, yaw: float = 0.0, dt: float = 0.1, vx: float = 0.0):
        self.t += dt
        msg = Odometry()
        msg.header.stamp.sec = int(self.t)
        msg.header.stamp.nanosec = round((self.t % 1.0) * 1e9) % 1_000_000_000
        msg.pose.pose.position.x = x
        msg.twist.twist.linear.x = vx
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.pub.publish(msg)
        self.spin(0.1)

    def call(self, client, timeout: float = 5.0):
        future = client.call_async(Trigger.Request())
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            self.spin(0.02)
        return future.result()

    def close(self):
        self.node.run_shutdown_hooks()
        self.executor.shutdown()
        self.helper.destroy_node()
        self.node.destroy_node()


def readers(node, topic: str) -> int:
    """Return the subscriptions of node on topic."""
    return sum((getattr(s, 'topic_name', None) or s.topic) == topic for s in node.subscriptions)


def test_status_is_typed_and_restart_needs_gap_and_origin():
    compat.init()
    rig = Rig('monitor_restart')
    try:
        assert (
            readers(rig.node, '/Odometry') == readers(rig.node, '/monitor_restart/leg_odom') == 1
        )
        rig.wait_matched()
        rig.spin(0.3)
        assert rig.status.last.state == OdometryStatus.INITIALIZING
        for k in range(10):
            rig.odom(x=0.05 * k)
        last = rig.status.last
        assert last.state == OdometryStatus.OK and last.message == ''
        assert 0.3 < last.speed < 0.7
        rig.spin(1.0)  # estimator down (respawn): stale
        assert rig.status.last.state == OdometryStatus.LOST
        rig.odom(x=0.0, dt=4.0)  # back at the origin after the gap
        assert rig.restarts.wait(1, timeout=2.0)
        assert rig.status.last.state == OdometryStatus.LOST
        assert rig.status.last.message.startswith('restarted')
    finally:
        rig.close()
        compat.try_shutdown()


def test_one_topic_for_the_estimator_and_the_robot_is_read_once():
    """The S10: both topics name the robot odometry; one reader feeds the pose and speed checks."""
    compat.init()
    rig = Rig('monitor_same', extra=(Parameter('leg_odom_topic', value='Odometry'),))
    try:
        assert readers(rig.node, '/Odometry') == 1 and len(list(rig.node.subscriptions)) == 1
        rig.wait_matched()
        for k in range(10):  # the poses move at 0.5 m/s, the twist says 1 m/s
            rig.odom(x=0.05 * k, vx=1.0)
        last = rig.status.last
        assert last.state == OdometryStatus.DEGRADED and 0.3 < last.speed < 0.7
        assert 'robot 1.00 m/s' in last.message  # the twist of the same messages
        rig.spin(1.0)  # stale_sec 0.5 without odometry
        assert rig.status.last.state == OdometryStatus.LOST
    finally:
        rig.close()
        compat.try_shutdown()


def test_jump_away_from_the_origin_raises_restarted():
    """A jump that does not end at the origin leaves map -> odom wrong just the same."""
    compat.init()
    rig = Rig('monitor_jump')
    try:
        rig.wait_matched()
        for k in range(10):
            rig.odom(x=0.05 * k)
        assert rig.status.last.state == OdometryStatus.OK
        assert not rig.restarts.messages
        rig.odom(x=5.45)  # 5 m in 0.1 s, 5.45 m from the origin
        assert rig.spin_until(lambda: rig.restarts.messages)
        assert rig.spin_until(lambda: rig.status.last.message.startswith('jumped'))
        assert rig.status.last.state == OdometryStatus.LOST
        for k in range(1, 6):  # the robot walks on from there: no second signal
            rig.odom(x=5.45 + 0.05 * k)
        assert len(rig.restarts.messages) == 1
    finally:
        rig.close()
        compat.try_shutdown()


def test_turn_in_place_at_the_start_is_no_restart():
    """#7 through the node: yaw 90 -> 0 deg at 2 cm from the start."""
    compat.init()
    rig = Rig('monitor_turn')
    try:
        rig.wait_matched()
        for k in range(19):
            rig.odom(x=0.02, yaw=math.radians(90.0 - 5.0 * k))
        rig.spin(0.3)
        assert not rig.restarts.messages
        assert rig.status.last.state == OdometryStatus.OK
    finally:
        rig.close()
        compat.try_shutdown()


def test_pitched_imu_rotated_into_the_body_leaves_odom_level():
    """An IMU pitched 90 deg on a level body: by the TF of its frame, odom is not tilted."""
    compat.init()
    topic = '/monitor_pitch/imu'
    extra = (
        Parameter('imu_topic', value=topic),
        Parameter('robot.sensors.imus', value=['main']),
        Parameter('robot.sensors.imu.main.topic', value=topic),
        Parameter('robot.sensors.imu.main.frame', value='imu_pitched'),
        Parameter('robot.odometry.imu', value='main'),
        Parameter('robot.odometry.urdf_frame', value='body'),
    )
    rig = Rig('monitor_pitch', extra=extra)
    try:
        pitch = np.eye(4)  # body <- IMU: pitched 90 deg, IMU x along body -z
        pitch[:3, :3] = ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
        TfPublisher(rig.helper).send_static([(pitch, 'body', 'imu_pitched')])
        imu = rig.helper.create_publisher(Imu, topic, SENSOR)
        sample = Imu()
        sample.header.frame_id = 'livox_frame'  # the described frame wins
        sample.linear_acceleration.x = -9.81  # gravity on IMU -x: body +z
        rig.wait_matched()
        for _ in range(20):  # standing still for 2 s
            for _ in range(10):
                imu.publish(sample)
                rig.spin(0.01)
            rig.odom(x=0.0, dt=0.1)
        samples = rig.node.monitor.imu.samples
        assert samples, 'no IMU sample reached the tilt window'
        assert np.allclose(samples[-1][2], (0.0, 0.0, 9.81))  # body <- IMU, not IMU <- body
        last = rig.status.last
        assert last.state == OdometryStatus.OK, last.message
        topics = {s.topic_name for s in rig.node.subscriptions}
        assert '/tf_static' in topics and '/tf' not in topics  # the URDF only: no /tf listener
    finally:
        rig.close()
        compat.try_shutdown()


def test_invalid_parameter_set_is_rejected():
    compat.init()
    node = OdometryMonitorNode(parameter_overrides=[Parameter('imu_topic', value='')])
    try:
        result = node.set_parameters([Parameter('restart.gap_sec', value=0.2)])[0]
        assert not result.successful  # must stay above stale_sec
        assert node.set_parameters([Parameter('hold_sec', value=1.0)])[0].successful
        assert node.monitor.config.hold_sec == 1.0
    finally:
        node.destroy_node()
        compat.try_shutdown()


def test_empty_odom_topic_is_lost_and_names_the_parameter():
    """No estimator topic by default: LOST, and the status says which parameter to set."""
    compat.init()
    node = OdometryMonitorNode(
        parameter_overrides=[
            Parameter('imu_topic', value=''),
            Parameter('trip.enabled', value=False),
        ]
    )
    helper = rclpy.create_node('monitor_no_topic_helper')
    status = Collector(helper, OdometryStatus, 'odometry/status', LATCHED)
    executor = compat.make_executor(1, events=True)
    executor.add_node(node)
    executor.add_node(helper)
    try:
        end = time.monotonic() + 3.0
        while status.last is None and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
        assert status.last.state == OdometryStatus.LOST
        assert 'odom_topic' in status.last.message
        assert node.count_subscribers('/Odometry') == 0
    finally:
        executor.shutdown()
        helper.destroy_node()
        node.destroy_node()
        compat.try_shutdown()


def test_trip_is_counted_kept_across_a_restart_and_reset(tmp_path):
    """odometry/trip from the poses; the totals survive a restart; odometry/trip_reset zeroes."""
    file = str(tmp_path / 'trip.json')
    compat.init()
    rig = Rig('monitor_trip', trip_file=file)
    try:
        rig.wait_matched()
        for k in range(1, 31):  # 3 s at 0.5 m/s
            rig.odom(x=0.05 * k)
        rig.spin(0.6)
        last = rig.trip.last
        assert 1.3 < last.distance < 1.6
        assert 0.4 < last.speed < 0.6 and 0.4 < last.max_speed < 0.6
        assert 0.4 < last.average < 0.6 and 2.5 < last.moving_sec < 3.2
        assert last.since.sec > 1_600_000_000  # wall clock of the reset (the start here)
    finally:
        rig.close()
    with open(file, encoding='utf-8') as f:
        kept = json.load(f)
    assert 1.3 < kept['distance_m'] < 1.6

    rig = Rig('monitor_trip2', trip_file=file)  # the robot restarts
    try:
        rig.wait_matched()
        rig.spin(0.6)
        assert abs(rig.trip.last.distance - kept['distance_m']) < 1e-3
        reset = rig.helper.create_client(Trigger, 'odometry/trip_reset')
        assert reset.wait_for_service(timeout_sec=5.0)
        response = rig.call(reset)
        assert response.success and 'was 1.' in response.message
        rig.spin(0.6)
        assert rig.trip.last.distance == 0.0 and rig.trip.last.max_speed == 0.0
    finally:
        rig.close()
        compat.try_shutdown()
    with open(file, encoding='utf-8') as f:
        assert json.load(f)['distance_m'] == 0.0
