"""In-process tests of sim_robot_node: outputs, frames, commands, collisions, latency, dropouts."""

from __future__ import annotations

import itertools
import math
from pathlib import Path
import time

from config_files import sim_params
from geometry_msgs.msg import (
    Pose,
    PoseArray,
    PoseStamped,
    PoseWithCovarianceStamped,
    Twist,
    Vector3,
)
from nav_msgs.msg import Odometry
import numpy as np
import pytest
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState, Imu, PointCloud2
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
import yaml

from dharma_interfaces.msg import LocalizationStatus
from dharma_sim.core.dock import DOCK_SERVICES
from dharma_sim.sim_robot_node import SimRobotNode
from dharma_utils.config import entries
from dharma_utils.math import Pose2D
from dharma_utils.robot import RobotProfile
from dharma_utils.ros import LATCHED, DharmaNode, compat
from dharma_utils.ros.pointcloud import read_xyz
from dharma_utils.ros.time import to_sec
from dharma_utils.testing import Collector, Spinner, wait_for

WORLD = str(Path(__file__).resolve().parents[2] / 'config' / 'worlds' / 'mall_loop.yaml')
ROBOT = str(Path(__file__).resolve().parents[2] / 'config' / 'robot.yaml')
CAMERA = 'camera_color_optical_frame'  # the TF parent of every tag, as under a detector
NAMES = itertools.count()


def world_facing_the_dock(tmp_path) -> str:
    """Return the mall world starting 1.5 m in front of the dock tag, facing it."""
    data = yaml.safe_load(Path(WORLD).read_text(encoding='utf-8'))
    data['start'] = [-4.5, 0.0, 180.0]
    world = tmp_path / 'facing_the_dock.yaml'
    world.write_text(yaml.safe_dump(data), encoding='utf-8')
    return str(world)


class Rig:
    """The node under test and a probe node, spun in the background."""

    def __init__(self, namespace: str = '', **params):
        compat.init()
        values = {**sim_params(), 'world_file': WORLD, **params}  # config/sim.yaml, as launched
        ns = str(values.get('robot_ns', '')).strip('/')
        driver = f'/{ns}/' if ns else '/'  # the probe is in the root namespace
        self.node = SimRobotNode(
            parameter_overrides=[Parameter(k, value=v) for k, v in values.items()],
            namespace=namespace,
            cli_args=['--ros-args', '--params-file', ROBOT],  # as the launch passes it
        )
        self.probe = DharmaNode(f'sim_test_probe_{next(NAMES)}')
        p = self.probe
        self.lio = Collector(p, Odometry, '/Odometry')
        self.cloud = Collector(p, PointCloud2, '/cloud_registered_body')
        self.imu = Collector(p, Imu, '/livox/imu', 50)
        self.odom = Collector(p, Odometry, f'{driver}odom')
        self.battery = Collector(p, BatteryState, f'{driver}battery')
        self.truth = Collector(p, PoseStamped, 'sim/ground_truth', 50)
        self.collision = Collector(p, Bool, 'sim/collision', LATCHED)
        self.initial = Collector(p, PoseWithCovarianceStamped, 'initialpose')
        self.cmd_pub = p.create_publisher(Twist, f'{driver}cmd_vel', 10)
        self.obstacle_pub = p.create_publisher(PoseArray, 'sim/obstacles', 10)
        self.status_pub = p.latched(LocalizationStatus, 'localization/status')
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(p)
        self.spinner = Spinner(executor)

    def drive(self, vx: float, seconds: float, vy: float = 0.0):
        """Publish a command at 20 Hz for seconds."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd_pub.publish(Twist(linear=Vector3(x=vx, y=vy)))
            time.sleep(0.05)

    def place(self, pose: Pose2D):
        """Put the body at pose between two callbacks: a write from this thread races a step."""
        task = self.spinner.executor.create_task(setattr, self.node.sim.body, 'pose', pose)
        assert wait_for(task.done, 5.0)

    def close(self):
        """Stop spinning and shut down."""
        self.spinner.stop()
        self.probe.destroy_node()
        self.node.destroy_node()
        compat.try_shutdown()


@pytest.fixture
def rig():
    """A rig with the default world and parameters, the driver under /robot."""
    r = Rig(robot_ns='robot')
    yield r
    r.close()


def test_publishes_what_the_stack_expects(rig):
    """Smoke: FAST-LIO outputs, IMU, driver topics, ground truth and URDF TF."""
    for collector in (rig.lio, rig.cloud, rig.imu, rig.odom, rig.battery, rig.truth):
        assert collector.wait(1, 5.0), collector.subscription.topic_name
    lio, cloud = rig.lio.last, rig.cloud.last
    assert (lio.header.frame_id, lio.child_frame_id) == ('camera_init', 'body')
    assert cloud.header.frame_id == 'body'
    assert len(read_xyz(cloud)) >= 100  # perception's blind.min_points
    assert rig.imu.last.linear_acceleration.z == pytest.approx(1.0, abs=0.02)  # in g
    assert rig.odom.last.header.frame_id == 'odom' and rig.odom.last.child_frame_id == 'base_link'
    assert rig.truth.last.header.frame_id == 'map'
    assert rig.truth.last.pose.position.x == pytest.approx(-4.5, abs=1e-6)
    assert rig.collision.wait(1, 2.0) and rig.collision.last.data is False
    tf = rig.probe.tf
    assert wait_for(lambda: tf.static('base_link', 'livox_imu_frame') is not None, 5.0)
    base_imu = tf.static('base_link', 'livox_imu_frame')
    assert base_imu[:3, 3] == pytest.approx([0.14111, 0.0, 0.13186], abs=1e-6)  # #11
    assert wait_for(lambda: tf.lookup('camera_init', 'body') is not None, 5.0)


def test_cloud_in_body_frame_sees_the_east_wall(rig):
    """The cloud is in the IMU frame: the wall 1.5 m below the start corridor is at y ~ -1.5."""
    assert rig.cloud.wait(1, 5.0)
    points = read_xyz(rig.cloud.last)
    right = points[(np.abs(points[:, 0]) < 0.05) & (points[:, 1] < 0.0) & (points[:, 2] > -0.2)]
    assert len(right) > 0
    assert right[:, 1].max() == pytest.approx(-1.5, abs=0.06)  # south wall at y = -4.5


def test_commands_move_the_robot_and_odometry_follows(rig):
    """cmd_vel drives the body forward; /Odometry follows; a stale command stops it."""
    assert rig.truth.wait(1, 5.0)
    rig.drive(0.5, 1.5)
    moved = rig.truth.last.pose.position.x + 4.5
    assert moved > 0.2
    assert rig.lio.last.pose.pose.position.x == pytest.approx(moved, abs=0.1)
    time.sleep(1.5)  # timeout 0.5 s, then braking
    x = rig.truth.last.pose.position.x
    time.sleep(0.3)
    assert rig.truth.last.pose.position.x == pytest.approx(x, abs=1e-3)


def test_no_true_initial_pose_by_default(rig):
    """A13: the true pose is not handed to localization unless initial_pose_hz asks for it."""
    assert rig.node.cfg.initial_pose_hz == 0.0
    assert wait_for(lambda: rig.probe.count_publishers('sim/ground_truth') == 1, 5.0)
    assert rig.probe.count_publishers('initialpose') == 0  # RViz alone publishes there
    assert rig.truth.wait(1, 5.0) and not rig.initial.messages


def test_initial_pose_only_while_not_localized():
    """initialpose at the true pose while localization is silent or NONE, not while LOCALIZED."""
    rig = Rig(initial_pose_hz=5.0)
    try:
        assert rig.initial.wait(1, 3.0)
        msg = rig.initial.last
        assert msg.header.frame_id == 'map' and msg.pose.pose.position.x == pytest.approx(-4.5)
        assert msg.pose.covariance[0] > 0.0
        rig.status_pub.publish(LocalizationStatus(state=LocalizationStatus.LOCALIZED))
        assert wait_for(lambda: rig.node.localization == LocalizationStatus.LOCALIZED, 3.0)
        time.sleep(0.2)  # one may still be on its way
        count = len(rig.initial.messages)
        time.sleep(0.6)
        assert len(rig.initial.messages) == count
        rig.status_pub.publish(LocalizationStatus(state=LocalizationStatus.NONE))
        assert rig.initial.wait(count + 1, 3.0)
    finally:
        rig.close()


def test_initial_pose_topic_is_relative():
    """In a namespace the pose goes to the localization of that namespace, like its status."""
    r = Rig(namespace='robot1', initial_pose_hz=5.0)
    try:
        own = Collector(r.probe, PoseWithCovarianceStamped, '/robot1/initialpose')
        assert own.wait(1, 3.0)
        assert own.last.pose.pose.position.x == pytest.approx(-4.5)
        assert r.probe.count_publishers('/initialpose') == 0 and not r.initial.messages
    finally:
        r.close()


def test_collision_latches_and_stops(rig):
    """A person dropped ahead: driving into them stops the body and latches sim/collision."""
    assert rig.collision.wait(1, 5.0)
    person = PoseArray(poses=[Pose()])
    person.poses[0].position.x, person.poses[0].position.y = -3.5, -3.0
    for _ in range(10):
        rig.obstacle_pub.publish(person)
        if wait_for(lambda: len(rig.node.sim.dynamic) == 1, 0.2):
            break
    rig.drive(0.6, 3.0)
    assert wait_for(lambda: rig.collision.last.data is True, 2.0)
    x = rig.truth.last.pose.position.x
    assert x < -3.5 - 0.25 - 0.40 + 0.05  # the front edge stopped at the person
    rig.obstacle_pub.publish(PoseArray())
    time.sleep(0.3)
    assert rig.collision.last.data is True  # stays latched


def test_service_inspect_answers_clear(rig):
    """sim/inspect answers clear with the position."""
    client = rig.probe.create_client(Trigger, 'sim/inspect')
    response = rig.spinner.call(client, Trigger.Request())
    assert response.success and response.message.startswith('clear')


def test_dock_services_and_the_dock_tag_on_tf(tmp_path):
    """The dock tag is on TF from base_link (through the camera); sit and charge like a driver."""
    rig = Rig(world_file=world_facing_the_dock(tmp_path))  # no jump: an image shows a real pose
    try:
        station = rig.node.sim.station
        tf = rig.probe.tf
        assert wait_for(lambda: tf.lookup('base_link', 'charging_dock') is not None, 5.0)
        seen = tf.lookup('base_link', 'charging_dock').matrix
        assert seen[0, 3] == pytest.approx(1.5 - 0.0, abs=0.02)  # 1.5 m ahead
        call = lambda hook: rig.spinner.call(  # noqa: E731  the services the hooks name
            rig.probe.create_client(Trigger, DOCK_SERVICES[hook]), Trigger.Request()
        )
        assert not call('start_charge').success  # standing
        assert call('engage').success and station.sitting
        assert not call('start_charge').success  # not on the contacts
        rig.place(station.contact)
        assert call('start_charge').success
        charging = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        last = lambda: rig.battery.last  # noqa: E731
        assert wait_for(lambda: last() is not None and last().power_supply_status == charging, 3.0)
        assert not call('release').success  # charging
        assert call('stop_charge').success and call('release').success and not station.sitting
    finally:
        rig.close()


def test_tags_are_under_the_camera_frame_like_a_detector(tmp_path):
    """A13: TF camera -> tag as a detector publishes it, the camera on the URDF (static)."""
    r = Rig(world_file=world_facing_the_dock(tmp_path), **{'camera.noise_m': 0.0})
    try:
        tf = r.probe.tf
        assert wait_for(lambda: tf.lookup(CAMERA, 'charging_dock') is not None, 5.0)
        # /tf_static may arrive after /tf under load: wait for it before reading it
        assert wait_for(lambda: tf.static('base_link', CAMERA) is not None, 5.0)
        edges = tf.edge_ages()  # the dynamic edges: child -> (parent, age)
        assert edges['charging_dock'][0] == CAMERA  # where the tag input looks it up
        assert CAMERA not in edges  # static, like a URDF joint
        base_camera = tf.static('base_link', CAMERA)
        assert base_camera[:3, 3] == pytest.approx([0.30, 0.0, 0.25], abs=1e-6)
        assert base_camera[:3, 2] == pytest.approx([1.0, 0.0, 0.0], abs=1e-6)  # optical z: ahead
        seen = tf.lookup(CAMERA, 'charging_dock').matrix
        assert seen[:3, 3] == pytest.approx([0.0, -0.05, 1.2], abs=1e-6)
        assert seen[:3, :3] == pytest.approx(np.diag([-1.0, 1.0, -1.0]), abs=1e-6)  # head-on
    finally:
        r.close()


def test_camera_frame_is_a_parameter(tmp_path):
    """camera.frame names the frame of the product's camera."""
    r = Rig(world_file=world_facing_the_dock(tmp_path), **{'camera.frame': 'rear_optical'})
    try:
        tf = r.probe.tf
        assert wait_for(lambda: tf.lookup('rear_optical', 'charging_dock') is not None, 5.0)
        assert wait_for(lambda: tf.static('base_link', 'rear_optical') is not None, 5.0)
        assert tf.lookup(CAMERA, 'charging_dock') is None
    finally:
        r.close()


def test_stamps_carry_the_latency():
    """S1: cloud and odometry stamps are the receipt time minus the configured latency."""
    r = Rig(**{'latency.lidar_sec': 0.3, 'latency.odometry_sec': 0.2})
    try:
        assert r.cloud.wait(3, 5.0) and r.lio.wait(3, 5.0)
        now = r.probe.get_clock().now().nanoseconds * 1e-9
        assert 0.3 <= now - to_sec(r.cloud.last.header.stamp) < 0.3 + 0.3
        assert 0.2 <= now - to_sec(r.lio.last.header.stamp) < 0.2 + 0.3
    finally:
        r.close()


def test_tag_stamps_are_the_image_time(tmp_path):
    """A detection carries the stamp of its image, latency.camera_sec before it is published."""
    r = Rig(world_file=world_facing_the_dock(tmp_path), **{'latency.camera_sec': 0.4})
    try:
        tf = r.probe.tf
        assert wait_for(lambda: tf.lookup(CAMERA, 'charging_dock') is not None, 5.0)
        assert tf.lookup(CAMERA, 'charging_dock').age >= 0.4
    finally:
        r.close()


def test_scenario_dropout_silences_the_lidar(tmp_path):
    """A scenario LiDAR dropout stops the cloud; odometry and IMU continue; the seed is used."""
    scenario = tmp_path / 'blind.yaml'
    scenario.write_text('seed: 9\ndropouts:\n  - {start: 0.0, duration: 100.0, sensor: lidar}\n')
    r = Rig(scenario_file=str(scenario))
    try:
        assert r.lio.wait(5, 5.0) and r.imu.wait(5, 5.0)
        assert not r.cloud.messages
        assert r.node.cfg.seed == 9
    finally:
        r.close()


def test_the_robot_is_given_every_measured_field(rig):
    """S1: base_height, the footprint and the limits come from parameters, not defaults."""
    given = compat.parameter_overrides(rig.node)
    measured = ['robot.base_height'] + [
        f'robot.{e.name}'
        for e in entries(RobotProfile)
        if e.name.startswith(('footprint.', 'limits.'))
    ]
    assert [name for name in measured if name not in given] == []


def test_diff_robot_never_strafes():
    """robot.kinematics diff: a sideways command does not move the body."""
    r = Rig(**{'robot.kinematics': 'diff', 'robot.limits.max_vy': 0.0})
    try:
        assert r.truth.wait(1, 5.0)
        r.drive(0.0, 1.0, vy=0.5)
        assert r.truth.last.pose.position.y == pytest.approx(-3.0, abs=1e-6)
        assert math.isfinite(r.truth.last.pose.position.x)
    finally:
        r.close()


def test_every_topic_is_relative_under_a_namespace():
    """A10, T7: under /robot1 by default nothing leaves /robot1 (only TF is global)."""
    r = Rig(namespace='robot1')
    try:
        p = r.probe
        own = {
            'Odometry': Collector(p, Odometry, '/robot1/Odometry'),
            'cloud_registered_body': Collector(p, PointCloud2, '/robot1/cloud_registered_body'),
            'livox/imu': Collector(p, Imu, '/robot1/livox/imu', 50),
            'odom': Collector(p, Odometry, '/robot1/odom'),
            'battery': Collector(p, BatteryState, '/robot1/battery'),
        }
        truth = Collector(p, PoseStamped, '/robot1/sim/ground_truth', 50)
        for name, collector in own.items():
            assert collector.wait(1, 5.0), name
        for name in own:
            assert p.count_publishers(f'/{name}') == 0, name
        assert p.count_publishers('/robot/odom') == 0
        cmd = p.create_publisher(Twist, '/robot1/cmd_vel', 10)
        assert truth.wait(1, 5.0)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            cmd.publish(Twist(linear=Vector3(x=0.5)))
            time.sleep(0.05)
        assert truth.last.pose.position.x > -4.5 + 0.1
    finally:
        r.close()
