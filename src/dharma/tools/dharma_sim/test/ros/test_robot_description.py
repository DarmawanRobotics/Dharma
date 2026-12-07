"""sim_robot_node publishes on the topics and frames of the robot description (robot.*)."""

from __future__ import annotations

from pathlib import Path
import time

from config_files import sim_params
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped, Vector3
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState, Imu, PointCloud2

from dharma_sim.sim_robot_node import SimRobotNode
from dharma_utils.ros import DharmaNode, compat
from dharma_utils.testing import Collector, Spinner, wait_for

WORLD = str(Path(__file__).resolve().parents[2] / 'config' / 'worlds' / 'mall_loop.yaml')
DESCRIPTION = {
    'robot.sensors.imus': ['main'],
    'robot.sensors.imu.main.topic': '/airy/imu',
    'robot.sensors.imu.main.frame': 'airy_imu_frame',
    'robot.odometry.imu': 'main',
    'robot.odometry.topic': '/lio/odom',
    'robot.odometry.cloud_topic': '/lio/cloud',
    'robot.odometry.world_frame': 'lio_world',
    'robot.odometry.body_frame': 'lio_body',
    'robot_ns': '',  # empty: the described driver namespace applies
    'robot.driver.namespace': '',
    'robot.driver.cmd_vel_topic': '/cmd_vel',
    'robot.driver.odom_topic': 'wheel/odom',
    'robot.driver.battery_topic': '',
}


class Rig:
    """The node under test with the given parameters and a probe node, spun in the background."""

    def __init__(self, **params):
        compat.init()
        values = {**sim_params(), 'world_file': WORLD, **params}  # config/sim.yaml, as launched
        self.node = SimRobotNode(
            parameter_overrides=[Parameter(k, value=v) for k, v in values.items()]
        )
        self.probe = DharmaNode('sim_description_probe')
        self.truth = Collector(self.probe, PoseStamped, 'sim/ground_truth', 50)
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(self.probe)
        self.spinner = Spinner(executor)

    def drive(self, topic: str, msg_type, msg):
        """Publish msg on topic at 20 Hz for one second."""
        pub = self.probe.create_publisher(msg_type, topic, 10)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            pub.publish(msg)
            time.sleep(0.05)

    def close(self):
        """Stop spinning and shut down."""
        self.spinner.stop()
        self.probe.destroy_node()
        self.node.destroy_node()
        compat.try_shutdown()


def test_publishes_on_the_described_topics_and_frames():
    """S1: estimator outputs, IMU and driver topics and frames come from robot.*."""
    r = Rig(**DESCRIPTION)
    try:
        p = r.probe
        lio = Collector(p, Odometry, '/lio/odom')
        cloud = Collector(p, PointCloud2, '/lio/cloud')
        imu = Collector(p, Imu, '/airy/imu', 50)
        odom = Collector(p, Odometry, '/wheel/odom')
        for collector in (lio, cloud, imu, odom):
            assert collector.wait(1, 5.0), collector.subscription.topic_name
        assert (lio.last.header.frame_id, lio.last.child_frame_id) == ('lio_world', 'lio_body')
        assert cloud.last.header.frame_id == 'lio_body'
        assert imu.last.header.frame_id == 'airy_imu_frame'
        assert wait_for(lambda: p.tf.static('base_link', 'airy_imu_frame') is not None, 5.0)
        for old in ('/Odometry', '/cloud_registered_body', '/livox/imu', '/robot/odom'):
            assert p.count_publishers(old) == 0, old
        assert p.count_publishers('/robot/battery') == 0 and p.count_publishers('/battery') == 0
        assert r.truth.wait(1, 5.0)
        r.drive('/cmd_vel', Twist, Twist(linear=Vector3(x=0.5)))
        assert r.truth.last.pose.position.x > -4.5 + 0.1
    finally:
        r.close()


def test_twist_stamped_commands_when_described():
    """robot.driver.cmd_vel_type twist_stamped: the sim takes TwistStamped on cmd_vel."""
    r = Rig(**{'robot.driver.cmd_vel_type': 'twist_stamped'})
    try:
        assert wait_for(lambda: r.probe.count_publishers('/robot/battery') == 1, 5.0)
        assert r.truth.wait(1, 5.0)
        command = TwistStamped()
        command.twist.linear.x = 0.5
        r.drive('/robot/cmd_vel', TwistStamped, command)
        assert r.truth.last.pose.position.x > -4.5 + 0.1
    finally:
        r.close()


def test_battery_follows_the_described_driver():
    """A described battery topic is where the sim publishes BatteryState."""
    described = {'robot.driver.namespace': 'base', 'robot.driver.battery_topic': 'power'}
    r = Rig(robot_ns='', **described)
    try:
        battery = Collector(r.probe, BatteryState, '/base/power')
        assert battery.wait(1, 5.0)
    finally:
        r.close()
