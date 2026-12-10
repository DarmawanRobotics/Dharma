"""lidar_sector_node levels with odom -> base near the cloud, else with the robot profile's IMU."""

from __future__ import annotations

import itertools
import math

from livox_pack import pack
import numpy as np
import pytest
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu

from dharma_interfaces.msg import SectorScan
from dharma_perception.lidar_sector_node import LidarSectorNode
from dharma_utils.math import make_transform, quat_from_rpy, quat_to_matrix
from dharma_utils.ros import DharmaNode, compat
from dharma_utils.ros.time import to_stamp
from dharma_utils.testing import Collector, Spinner, wait_for

MOUNT_Z = 0.2  # base_link -> livox_frame
BASE_HEIGHT = 0.35
PITCH = math.radians(3.0)  # the body pitched nose down
NAMES = itertools.count()
DESCRIBED_IMU = {
    'robot.sensors.imus': ['main'],
    'robot.sensors.imu.main.topic': '/test/imu',
    'robot.sensors.imu.main.frame': 'imu_link',
}


def pitched_floor() -> np.ndarray:
    """The floor beyond 1 m as the LiDAR of the pitched body sees it (livox_frame)."""
    xs, ys = np.meshgrid(np.linspace(-6, 6, 61), np.linspace(-6, 6, 61))
    floor = np.column_stack((xs.ravel(), ys.ravel(), np.full(xs.size, -BASE_HEIGHT)))
    floor = floor[np.hypot(floor[:, 0], floor[:, 1]) > 1.0]
    tilt = make_transform(quat=quat_from_rpy(0.0, PITCH, 0.0))[:3, :3]
    return floor @ tilt - [0.0, 0.0, MOUNT_Z]


class ImuRig:
    """The node with an IMU in its robot profile and no odom -> base TF; the IMU at 100 Hz."""

    def __init__(self, **params):
        compat.init()
        defaults = {
            'input.type': 'livox_custom',
            'input.livox_topic': 'livox/lidar',
            'input.timeout_sec': 3.0,
            'robot.base_height': BASE_HEIGHT,
            'memory.enabled': False,
            **DESCRIBED_IMU,
        }
        overrides = [Parameter(k, value=v) for k, v in {**defaults, **params}.items()]
        self.node = LidarSectorNode(parameter_overrides=overrides)
        self.helper = DharmaNode(f'tilt_imu_helper_{next(NAMES)}')
        self.helper.tf_out.send_static(
            [
                (make_transform((0.0, 0.0, MOUNT_Z)), 'base_link', 'livox_frame'),
                (make_transform((0.01, 0.03, 0.06)), 'base_link', 'imu_link'),
            ]
        )
        self.safety = Collector(self.helper, SectorScan, 'perception/safety_scan')
        self.imu_pub = self.helper.create_publisher(Imu, '/test/imu', 10)
        self.imu_on = True
        self.quat = quat_from_rpy(0.0, PITCH, 1.2)  # any heading: the yaw is left out
        self.helper.every(0.01, self._imu)
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(self.helper)
        self.spinner = Spinner(executor)
        assert wait_for(lambda: self.node.tf.static('base_link', 'livox_frame') is not None, 5.0)

    def _imu(self):
        if not self.imu_on:
            return
        msg = Imu()
        msg.header.frame_id = 'imu_link'
        msg.header.stamp = self.helper.get_clock().now().to_msg()
        o, a = msg.orientation, msg.linear_acceleration
        o.x, o.y, o.z, o.w = self.quat
        a.x, a.y, a.z = (9.81 * quat_to_matrix(self.quat)[2]).tolist()  # standing: gravity, up
        self.imu_pub.publish(msg)

    def now(self) -> float:
        """Return the clock of the node (s)."""
        return self.node.now_sec()

    def scan(self, stamp: float) -> SectorScan:
        """Feed the pitched floor stamped stamp (s); return the next safety scan."""
        before = len(self.safety.messages)
        t = to_stamp(stamp)
        self.node.on_input(pack(pitched_floor(), sec=t.sec, nanosec=t.nanosec))
        assert wait_for(lambda: len(self.safety.messages) > before, 3.0)
        return self.safety.last

    def close(self):
        """Stop spinning and shut down; the IMU's thread stops with the node."""
        listener = self.node.leveling.listener
        self.spinner.stop()
        self.helper.destroy_node()
        self.node.destroy_node()
        assert listener is None or not listener.thread.is_alive()
        compat.try_shutdown()


def blocked(scan: SectorScan) -> bool:
    """True when every sector is BLOCKED."""
    return len(scan.ranges) > 0 and all(r <= SectorScan.BLOCKED for r in scan.ranges)


@pytest.fixture
def rig():
    """The node with an IMU and no odometry."""
    r = ImuRig()
    yield r
    r.close()


def test_a_fresh_imu_levels_the_scan_without_odometry(rig):
    """No odom -> base: the IMU sample at the cloud's stamp levels it, the floor is free."""
    assert rig.node.leveling.describe() == 'TF, IMU /test/imu'
    assert wait_for(lambda: rig.node.leveling.leveler.newest() is not None, 5.0)
    safety = rig.scan(rig.now() - 0.1)  # stamped at its first point, read a little later
    assert not blocked(safety)
    assert all(v == pytest.approx(4.0) for v in safety.ranges)
    assert rig.node.leveling.source == 'imu'


def test_odometry_behind_the_clock_but_near_the_cloud_levels(rig):
    """odom -> base 0.3 s behind the clock, 0.1 s behind the cloud: TF levels, not the IMU."""
    rig.imu_on = False
    stamp = rig.now() - 0.2  # the S10's cloud: read 0.13-0.2 s after its stamp
    odom_base = make_transform((1.0, 2.0, BASE_HEIGHT), quat_from_rpy(0.0, PITCH, 0.5))
    rig.helper.tf_out.send(odom_base, 'odom', 'base_link', to_stamp(stamp - 0.1))
    assert wait_for(lambda: rig.node.tf.lookup('odom', 'base_link') is not None, 5.0)
    safety = rig.scan(stamp)
    assert not blocked(safety)
    assert all(v == pytest.approx(4.0) for v in safety.ranges)
    assert rig.node.leveling.source == 'tf'


def test_without_tf_and_imu_the_scan_blocks(rig):
    """The IMU falls silent too: a cloud beyond filter.tilt_max_age of it is BLOCKED again."""
    assert wait_for(lambda: rig.node.leveling.leveler.newest() is not None, 5.0)
    rig.imu_on = False
    wait_for(lambda: False, 0.4)  # the newest IMU sample 0.4 s before the next cloud
    assert blocked(rig.scan(rig.now()))
    assert rig.node.leveling.source == ''


def test_an_imu_without_orientation_does_not_level(rig):
    """livox_ros_driver2's IMU: orientation (0, 0, 0, 1), the message default, is no level base."""
    rig.quat = (0.0, 0.0, 0.0, 1.0)
    wait_for(lambda: False, 0.2)  # only default orientations near the next cloud
    assert blocked(rig.scan(rig.now() - 0.05))
    assert rig.node.leveling.source == ''


def test_with_the_obstacle_memory_odometry_must_be_fresh_by_the_clock():
    """memory.enabled places the cloud with its odom pose: TF 0.3 s old BLOCKS, as before."""
    r = ImuRig(**{'memory.enabled': True})
    try:
        stamp = r.now() - 0.2
        odom_base = make_transform((1.0, 2.0, BASE_HEIGHT), quat_from_rpy(0.0, PITCH, 0.5))
        r.helper.tf_out.send(odom_base, 'odom', 'base_link', to_stamp(stamp - 0.1))
        assert wait_for(lambda: r.node.tf.lookup('odom', 'base_link') is not None, 5.0)
        assert blocked(r.scan(stamp))
        assert 'memory.enabled places the cloud' in r.node.leveling.tf_error
    finally:
        r.close()


def test_with_the_obstacle_memory_the_imu_does_not_level():
    """memory.enabled: a cloud without the odom pose would clear the memory, so it BLOCKS."""
    r = ImuRig(**{'memory.enabled': True})
    try:
        assert 'memory.enabled' in r.node.leveling.describe()
        assert r.node.leveling.listener is None
        wait_for(lambda: False, 0.3)
        assert blocked(r.scan(r.now()))
    finally:
        r.close()


def test_level_source_imu_levels_with_the_imu_over_a_drifted_odometry():
    """level_source imu: odom -> base pitched 4.2 deg off, the IMU levels; TF without the IMU."""
    r = ImuRig(**{'filter.level_source': 'imu'})
    try:
        assert r.node.leveling.describe() == 'IMU /test/imu, TF'
        assert wait_for(lambda: r.node.leveling.leveler.newest() is not None, 5.0)
        stamp = r.now() - 0.1
        drifted = quat_from_rpy(0.0, PITCH + math.radians(4.2), 0.5)  # FAST-LIO after a reboot
        odom_base = make_transform((1.0, 2.0, BASE_HEIGHT), drifted)
        r.helper.tf_out.send(odom_base, 'odom', 'base_link', to_stamp(stamp))
        assert wait_for(lambda: r.node.tf.lookup('odom', 'base_link') is not None, 5.0)
        safety = r.scan(stamp)
        assert all(v == pytest.approx(4.0) for v in safety.ranges)  # no phantom floor
        assert r.node.leveling.source == 'imu'
        r.imu_on = False  # the IMU falls silent: odom -> base near the cloud levels it
        wait_for(lambda: False, 0.4)
        stamp = r.now() - 0.1
        level = make_transform((1.0, 2.0, BASE_HEIGHT), quat_from_rpy(0.0, PITCH, 0.5))
        r.helper.tf_out.send(level, 'odom', 'base_link', to_stamp(stamp))
        assert wait_for(lambda: r.node.tf.lookup('odom', 'base_link').stamp >= stamp - 1e-6, 5.0)
        level_at = r.node.leveling.at(stamp)
        assert level_at.source == 'tf' and 'from the cloud' in level_at.reason
        assert not blocked(r.scan(stamp))
    finally:
        r.close()
