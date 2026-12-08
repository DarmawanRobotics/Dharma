"""wait_still: argument parsing, the gate node on a fake IMU, the exec of the command."""

from __future__ import annotations

import math
import os
import signal
import subprocess
import sys
import time

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu

from dharma_odometry.core.still import REFUSED
from dharma_odometry.wait_still import StillGateNode, split_args
from dharma_utils.ros import compat
from dharma_utils.ros.tf import TfPublisher


def test_split_args(tmp_path):
    a, b = tmp_path / 'a.yaml', tmp_path / 'site.yaml'
    a.write_text('{}\n')
    b.write_text('{}\n')
    ros, cmd = split_args(['--params-file', str(a), '--', '/bin/fl', '--ros-args', '-r', 'x'])
    assert ros == ['--ros-args', '--params-file', str(a)]
    assert cmd == ['/bin/fl', '--ros-args', '-r', 'x']
    assert split_args(['--', 'a']) == ([], ['a'])
    ros, _ = split_args(['--params-file', str(a), '--params-file', str(b), '--', 'x'])
    assert ros == ['--ros-args', '--params-file', str(a), '--params-file', str(b)]


@pytest.mark.parametrize(
    'argv',
    [['x'], ['--'], ['--params-file', '--', 'x'], ['--params-file', '/no/such.yaml', '--', 'x']],
)
def test_split_args_rejects_bad_usage(argv):
    with pytest.raises(SystemExit):
        split_args(argv)


def imu(tilt_deg: float = 0.0, gyro: float = 0.0) -> Imu:
    msg = Imu()
    t = math.radians(tilt_deg)
    msg.linear_acceleration.x, msg.linear_acceleration.z = math.sin(t), math.cos(t)
    msg.angular_velocity.z = gyro
    return msg


def drive(executor, pub, seconds: float, sample: Imu):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pub.publish(sample)
        stop = time.monotonic() + 0.005
        while time.monotonic() < stop:
            executor.spin_once(timeout_sec=0.001)


@pytest.mark.parametrize(('tilt_deg', 'gyro', 'released'), [(0.0, 0.0, True), (5.0, 0.0, False)])
def test_gate_node(tilt_deg, gyro, released):
    """Level and still: released; 5 deg tilted (above the 3 deg default): held."""
    compat.init()
    topic = f'/gate_test_{int(tilt_deg)}/imu'
    gate = StillGateNode(
        parameter_overrides=[
            Parameter('imu_topic', value=topic),
            Parameter('still_sec', value=0.5),
            Parameter('timeout_sec', value=0.0),
        ]
    )
    helper = rclpy.create_node(f'gate_test_helper_{int(tilt_deg)}')
    executor = SingleThreadedExecutor()
    executor.add_node(gate)
    executor.add_node(helper)
    try:
        pub = helper.create_publisher(Imu, topic, 50)
        drive(executor, pub, 1.5, imu(tilt_deg, gyro))
        assert gate.done is released
        if not released:
            assert gate.decision.reason.startswith('tilted')
    finally:
        executor.shutdown()
        helper.destroy_node()
        gate.destroy_node()
        compat.try_shutdown()


def body_imu_params(topic: str) -> list[Parameter]:
    """The robot description of an IMU whose estimator body is base_link."""
    return [
        Parameter('imu_topic', value=topic),
        Parameter('still_sec', value=0.5),
        Parameter('timeout_sec', value=0.0),
        Parameter('robot.sensors.imus', value=['main']),
        Parameter('robot.sensors.imu.main.topic', value=topic),
        Parameter('robot.odometry.imu', value='main'),
        Parameter('robot.odometry.urdf_frame', value='base_link'),
    ]


@pytest.mark.parametrize(('frame', 'released'), [('imu_flipped', True), ('imu_unknown', False)])
def test_gate_node_rotates_the_imu_into_the_body(frame, released):
    """Upside down on a level robot: released by the TF of its frame; no TF: held, named."""
    compat.init()
    topic = f'/gate_body_test_{frame}/imu'
    gate = StillGateNode(parameter_overrides=body_imu_params(topic))
    helper = rclpy.create_node(f'gate_body_helper_{frame}')
    executor = SingleThreadedExecutor()
    executor.add_node(gate)
    executor.add_node(helper)
    try:
        flip = np.diag([1.0, -1.0, -1.0, 1.0])  # roll 180 deg
        TfPublisher(helper).send_static([(flip, 'base_link', 'imu_flipped')])
        pub = helper.create_publisher(Imu, topic, 50)
        sample = imu()
        sample.linear_acceleration.z = -1.0
        sample.header.frame_id = frame
        drive(executor, pub, 1.5, sample)
        assert gate.done is released
        if not released:
            assert gate.decision.reason.startswith('no TF base_link <- imu_unknown')
    finally:
        executor.shutdown()
        helper.destroy_node()
        gate.destroy_node()
        compat.try_shutdown()


def test_empty_imu_topic_releases_the_gate_with_a_warning():
    """No IMU described: nothing to wait for, so the estimator starts and the log says why."""
    compat.init()
    gate = StillGateNode(parameter_overrides=[Parameter('timeout_sec', value=0.0)])
    executor = SingleThreadedExecutor()
    executor.add_node(gate)
    try:
        assert gate.done and not gate.decision.forced
        assert 'imu_topic' in gate.decision.reason
        assert gate.count_subscribers('/livox/imu') == 0
    finally:
        executor.shutdown()
        gate.destroy_node()
        compat.try_shutdown()


def test_timeout_execs_the_command(tmp_path):
    """Without IMU data the gate gives up after timeout_sec and execs the command."""
    params = tmp_path / 'gate.yaml'
    params.write_text(
        'odometry_gate:\n  ros__parameters:\n'
        '    imu_topic: /wait_still_exec_test/imu\n    timeout_sec: 0.5\n'
    )
    marker = tmp_path / 'started'
    command = [sys.executable, '-c', f'open({str(marker)!r}, "w").write("ok")']
    code = 'import sys; from dharma_odometry.wait_still import main; sys.exit(main(sys.argv[1:]))'
    result = subprocess.run(
        [sys.executable, '-c', code, '--params-file', str(params), '--', *command],
        env=os.environ.copy(),
        check=False,
        timeout=30,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert marker.read_text() == 'ok'


@pytest.mark.skipif(not os.path.isdir('/proc/self/fd'), reason='needs /proc')
def test_released_command_gets_no_descriptor_of_the_gate(tmp_path):
    """The gate execs without a DDS teardown: its sockets and files stay out of the command."""
    params = tmp_path / 'gate.yaml'
    params.write_text(
        'odometry_gate:\n  ros__parameters:\n'
        '    imu_topic: /wait_still_fd_test/imu\n    timeout_sec: 0.5\n'
    )
    listing = "import os; print(*os.listdir('/proc/self/fd'))"
    code = 'import sys; from dharma_odometry.wait_still import main; sys.exit(main(sys.argv[1:]))'
    result = subprocess.run(
        [sys.executable, '-c', code, '--params-file', str(params), '--', sys.executable, '-c',
         listing],
        env=os.environ.copy(),
        check=False,
        timeout=30,
        capture_output=True,
        text=True,
    )  # fmt: skip
    assert result.returncode == 0, result.stderr
    fds = {int(fd) for fd in result.stdout.strip().splitlines()[-1].split()}
    assert fds <= {0, 1, 2, 3}  # 3: the listing's own directory fd


def test_required_imu_without_imu_topic_refuses_the_command(tmp_path):
    """Review O2: an estimator that needs an IMU never starts unchecked; exit 78, named."""
    params = tmp_path / 'gate.yaml'
    params.write_text('odometry_gate:\n  ros__parameters:\n    timeout_sec: 0.5\n')
    marker = tmp_path / 'started'
    command = [sys.executable, '-c', f'open({str(marker)!r}, "w").write("ok")']
    code = 'import sys; from dharma_odometry.wait_still import main; sys.exit(main(sys.argv[1:]))'
    gate = [sys.executable, '-c', code, '--params-file', str(params), '--require-imu']
    result = subprocess.run(
        [*gate, '--', *command],
        env=os.environ.copy(),
        check=False,
        timeout=30,
        capture_output=True,
        text=True,
    )
    assert result.returncode == REFUSED, result.stderr
    assert 'imu_topic' in result.stderr + result.stdout
    assert 'wait_still:=false' in result.stderr + result.stdout
    assert not marker.exists()


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_signal_while_held_exits_without_the_command(tmp_path, sig):
    """Ctrl-C or SIGTERM while the start is held: exit 130, the command never runs (any distro)."""
    params = tmp_path / 'gate.yaml'
    params.write_text(
        'odometry_gate:\n  ros__parameters:\n'
        f'    imu_topic: /wait_still_signal_test_{int(sig)}/imu\n    timeout_sec: 60.0\n'
    )
    marker = tmp_path / 'started'
    command = [sys.executable, '-c', f'open({str(marker)!r}, "w").write("ok")']
    code = 'import sys; from dharma_odometry.wait_still import main; sys.exit(main(sys.argv[1:]))'
    proc = subprocess.Popen(
        [sys.executable, '-c', code, '--params-file', str(params), '--', *command],
        env=os.environ.copy(),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    try:
        for line in proc.stdout:  # the gate logs once it is spinning
            if 'holding the odometry start' in line:
                break
        proc.send_signal(sig)
        assert proc.wait(timeout=20) == 130
    finally:
        proc.kill()
        proc.stdout.close()
    assert not marker.exists()
