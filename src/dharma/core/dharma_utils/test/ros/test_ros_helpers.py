from __future__ import annotations

import array
from dataclasses import dataclass
import re
from types import SimpleNamespace

import numpy as np
import pytest
from rcl_interfaces.msg import ParameterType, ParameterValue
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from dharma_utils.config import ConfigError, param
from dharma_utils.math import Pose2D, make_transform, quat_from_rpy
from dharma_utils.ros import DharmaNode, compat
from dharma_utils.ros.convert import (
    matrix_to_pose,
    matrix_to_transform,
    parameter_number,
    pose2d_to_pose,
    pose_to_pose2d,
    response_success,
    transform_to_matrix,
)
from dharma_utils.ros.pointcloud import CloudError, read_xyz, xyz_cloud
from dharma_utils.testing import Spinner, wait_for


@dataclass(frozen=True)
class Cfg:
    gain: float = param(1.0, min=0.0, max=5.0)
    rate: float = param(10.0, min=1.0, max=50.0, live=False)
    names: tuple[str, ...] = param(())


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def test_config_binding(ros):
    node = DharmaNode('binding', parameter_overrides=[Parameter('gain', value=2)])
    cfg = node.declare_config(Cfg)
    robot = node.declare_robot()
    seen = []
    cfg.on_change(lambda old, new: seen.append((old.gain, new.gain)))
    assert cfg.gain == 2.0 and cfg.names == ()
    assert robot.footprint.front == pytest.approx(0.4)
    assert node.set_parameters([Parameter('gain', value=3.5)])[0].successful
    assert cfg.gain == 3.5 and seen == [(2.0, 3.5)]
    assert not node.set_parameters([Parameter('gain', value=9.0)])[0].successful
    assert not node.set_parameters([Parameter('rate', value=20.0)])[0].successful
    assert node.set_parameters([Parameter('names', value=['a', 'b'])])[0].successful
    assert cfg.names == ('a', 'b') and cfg.gain == 3.5
    node.destroy_node()


@dataclass(frozen=True)
class Mode:
    mode: str = param('slow', choices=('slow', 'fast'))


def test_a_refused_atomic_set_changes_no_section(ros):
    """A set spanning two sections that the later one refuses leaves the first one untouched."""
    node = DharmaNode('atomic')
    first, second = node.declare_config(Cfg, 'a.'), node.declare_config(Mode, 'b.')
    seen = []
    first.on_change(lambda old, new: seen.append(new.gain))
    change = [Parameter('a.gain', value=3.0), Parameter('b.mode', value='bad')]
    assert not node.set_parameters_atomically(change).successful
    assert first.gain == 1.0 and second.mode == 'slow' and seen == []
    assert node.get_parameter('a.gain').value == 1.0
    node.destroy_node()


def test_the_robot_profile_is_set_at_start_only(ros):
    """Two nodes must never hold different brake models: robot.* is read-only once declared."""
    overrides = [Parameter('robot.limits.max_decel', value=1.2)]
    node = DharmaNode('profile', parameter_overrides=overrides)
    robot = node.declare_robot()
    assert robot.limits.max_decel == pytest.approx(1.2)
    for name, value in (
        ('robot.limits.max_decel', 20.0),
        ('robot.footprint.front', 0.1),
        ('robot.base_height', 1.0),
        ('robot.kinematics', 'diff'),
        ('robot.frames.base', 'body'),
    ):
        assert not node.set_parameters([Parameter(name, value=value)])[0].successful, name
    assert robot.limits.max_decel == pytest.approx(1.2) and robot.frames.base == 'base_link'
    node.destroy_node()


def test_invalid_override_fails_at_start(ros):
    node = None
    with pytest.raises((ConfigError, Exception)):
        node = DharmaNode('bad', parameter_overrides=[Parameter('gain', value=-1.0)])
        node.declare_config(Cfg)


def test_guarded_timer_keeps_running(ros):
    node = DharmaNode('timer')
    calls = []

    def boom():
        calls.append(1)
        raise RuntimeError('boom')

    node.every(0.01, boom)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = Spinner(executor)
    assert wait_for(lambda: len(calls) >= 3, 2.0)
    spinner.stop()
    node.destroy_node()


def test_now_sec_is_the_node_clock_in_seconds(ros):
    node = DharmaNode('clock')
    before = node.get_clock().now().nanoseconds * 1e-9
    assert before <= node.now_sec() <= node.get_clock().now().nanoseconds * 1e-9
    node.destroy_node()


def test_tf_static_roundtrip(ros):
    node = DharmaNode('tf')
    m = make_transform((0.1, 0.0, 0.3), quat_from_rpy(0.0, 0.1, 0.2))
    node.tf_out.send_static([(m, 'base_link', 'lidar')])
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = Spinner(executor)
    assert wait_for(lambda: node.tf.static('base_link', 'lidar') is not None, 3.0)
    assert np.allclose(node.tf.static('base_link', 'lidar'), m)
    spinner.stop()
    node.destroy_node()


def test_namespaced_node_hears_the_global_tf(ros):
    """Foxy's TransformListener would subscribe to /<ns>/tf: TfCache uses /tf on every distro."""
    listener = DharmaNode('tf_listener', namespace='/robot_tf_ns')
    broadcaster = DharmaNode('tf_broadcaster')
    topics = {s.topic_name for s in listener.subscriptions}
    assert listener.tf.listener.tf_sub.topic_name == '/tf'
    assert {'/tf', '/tf_static'} <= {s.topic_name for s in listener.subscriptions}
    assert '/robot_tf_ns/tf' not in topics
    mount = make_transform((0.2, 0.0, 0.5), quat_from_rpy(0.0, 0.0, 0.0))
    odom = make_transform((1.0, 2.0, 0.0), quat_from_rpy(0.0, 0.0, 0.3))
    broadcaster.tf_out.send_static([(mount, 'base_link', 'lidar')])
    executor = SingleThreadedExecutor()
    executor.add_node(listener)
    executor.add_node(broadcaster)
    spinner = Spinner(executor)
    assert wait_for(lambda: listener.tf.static('base_link', 'lidar') is not None, 3.0)
    assert np.allclose(listener.tf.static('base_link', 'lidar'), mount)

    def dynamic_seen():
        broadcaster.tf_out.send(odom, 'odom', 'base_link')
        return listener.tf.lookup('odom', 'base_link') is not None

    assert wait_for(dynamic_seen, 3.0)
    assert np.allclose(listener.tf.lookup('odom', 'base_link').matrix, odom)
    assert 'base_link' in listener.tf.edge_ages()
    spinner.stop()
    listener.destroy_node()
    broadcaster.destroy_node()


def test_convert_roundtrip():
    m = make_transform((1.0, -2.0, 0.5), quat_from_rpy(0.3, -0.2, 2.0))
    pose = matrix_to_pose(m)
    assert np.allclose(
        make_transform(
            (pose.position.x, pose.position.y, pose.position.z),
            (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
        ),
        m,
    )
    assert np.allclose(transform_to_matrix(matrix_to_transform(m)), m)
    p = Pose2D(1.0, 2.0, -2.5)
    assert pose_to_pose2d(pose2d_to_pose(p)).to_array() == pytest.approx(p.to_array())


def test_pointcloud_roundtrip_and_errors():
    pts = np.array([[1, 2, 3], [4, 5, 6], [np.nan, 0, 0]], dtype=np.float32)
    msg = xyz_cloud(Header(frame_id='x'), pts)
    assert read_xyz(msg).tolist() == [[1, 2, 3], [4, 5, 6]]
    msg.data = bytes(msg.data)[:20]
    with pytest.raises(CloudError):
        read_xyz(msg)


def test_xyz_cloud_gives_the_setter_an_array(monkeypatch):
    """Foxy's and Humble's setters check every byte of any other value (4000 points: 48 000)."""
    handed = []
    setter = PointCloud2.data.fset

    def spy(msg, value):
        handed.append(value)
        setter(msg, value)

    monkeypatch.setattr(PointCloud2, 'data', PointCloud2.data.setter(spy))
    msg = xyz_cloud(Header(frame_id='x'), np.ones((4000, 3)))
    assert isinstance(handed[-1], array.array) and handed[-1].typecode == 'B'
    assert len(msg.data) == 48_000 and read_xyz(msg).shape == (4000, 3)


def test_node_logger_changes_level_at_one_call_site(ros):
    node = DharmaNode('levels')
    for level in ('info', 'error', 'warning', 'debug', 'info'):
        getattr(node.log, level)('same message', message='field named message')
    node.log.event('estop_engaged', message='kept as a field')
    node.destroy_node()


def test_ros_helpers_without_a_caller_are_gone():
    from dharma_utils.ros import convert
    from dharma_utils.ros import time as ros_time

    assert not hasattr(convert, 'pose_to_matrix')
    assert not hasattr(ros_time, 'stamp_age')


def test_a_node_declares_the_sensors_of_the_robot_description(ros):
    overrides = [
        Parameter('robot.sensors.lidars', value=['front', 'rear']),
        Parameter('robot.sensors.lidar.front.topic', value='/a'),
        Parameter('robot.sensors.lidar.front.frame', value='lidar_front'),
        Parameter('robot.sensors.lidar.rear.topic', value='/b'),
        Parameter('robot.sensors.lidar.rear.frame', value='lidar_rear'),
        Parameter('robot.sensors.imus', value=['main']),
        Parameter('robot.sensors.imu.main.topic', value='/imu'),
    ]
    node = DharmaNode('sensors_probe', parameter_overrides=overrides)
    try:
        robot = node.declare_robot()
        sensors = node.declare_sensors()  # declares robot.* once only
        assert node.declare_robot() is robot and node.declare_sensors() is sensors
        assert [name for name, _ in sensors.lidars] == ['front', 'rear']
        assert sensors.lidar('rear').topic == '/b' and sensors.imu('main').topic == '/imu'
        assert node.has_parameter('robot.sensors.lidar.rear.rate_hz')
        change = Parameter('robot.sensors.lidar.front.topic', value='/x')
        assert not node.set_parameters([change])[0].successful
    finally:
        node.destroy_node()


def test_a_misspelt_sensor_section_stops_declare_sensors(ros):
    overrides = [
        Parameter('robot.sensors.lidars', value=['front']),
        Parameter('robot.sensors.lidar.front.topic', value='/a'),
        Parameter('robot.sensors.lidar.front.frame', value='lidar_front'),
        Parameter('robot.sensors.lidar.fron.topic', value='/a'),
    ]
    node = DharmaNode('sensors_typo', parameter_overrides=overrides)
    try:
        with pytest.raises(ConfigError, match=re.escape('robot.sensors.lidar.fron.topic')):
            node.declare_sensors()
    finally:
        node.destroy_node()


def test_a_sensor_without_frame_stops_declare_sensors(ros):
    overrides = [
        Parameter('robot.sensors.lidars', value=['front']),
        Parameter('robot.sensors.lidar.front.topic', value='/a'),
    ]
    node = DharmaNode('sensors_no_frame', parameter_overrides=overrides)
    try:
        with pytest.raises(ConfigError, match=re.escape('robot.sensors.lidar.front.frame')):
            node.declare_sensors()
    finally:
        node.destroy_node()


def test_parameter_number_takes_doubles_and_integers_only():
    double = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=0.25)
    integer = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=3)
    text = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value='1.0')
    assert parameter_number(double) == 0.25
    assert parameter_number(integer) == 3.0 and isinstance(parameter_number(integer), float)
    assert parameter_number(text) is None
    assert parameter_number(ParameterValue()) is None  # PARAMETER_NOT_SET


def test_response_success_reads_trigger_like_answers():
    answer = SimpleNamespace(success=False, message='busy')  # std_srvs/Trigger and alike
    assert response_success(answer) == (False, 'busy')
    assert response_success(SimpleNamespace(success=1)) == (True, '')
    assert response_success(object()) == (True, '')  # an answer without the fields
