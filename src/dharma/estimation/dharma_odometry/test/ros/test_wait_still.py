"""wait_still: argument parsing, the gate node on a fake IMU, the exec of the command."""

import math
import os
import subprocess
import sys
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu

from dharma_odometry.wait_still import StillGateNode, split_args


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
    rclpy.init()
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
        rclpy.try_shutdown()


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
