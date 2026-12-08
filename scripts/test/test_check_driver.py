"""scripts/check_driver.py: the driver contract check, logic without ROS and one live run."""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import re
import subprocess
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / 'scripts' / 'check_driver.py'
SPEC = importlib.util.spec_from_file_location('check_driver', SCRIPT)
check = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = check
SPEC.loader.exec_module(check)


@pytest.mark.parametrize(
    ('namespace', 'name', 'expected'),
    [('robot', 'odom', '/robot/odom'), ('/a/b/', 'cmd_vel', '/a/b/cmd_vel'), ('', 'imu', '/imu')],
)
def test_full_name(namespace, name, expected):
    assert check.full_name(namespace, name) == expected


def test_rate_from_receive_times():
    assert check.measured_rate([]) is None
    assert check.measured_rate([1.0]) is None
    assert check.measured_rate([1.0, 1.0]) is None
    assert check.measured_rate([0.2, 0.0, 0.1]) == pytest.approx(10.0)


def test_rate_at_or_above_the_minimum_passes():
    ticks = [i / 20 for i in range(41)]
    assert check.evaluate_rate('odom', ticks, 20.0).status == check.PASS
    assert check.evaluate_rate('odom', ticks[::2], 20.0).status == check.FAIL  # 10 Hz
    jitter = [i / 19 for i in range(39)]  # 19 Hz: within the tolerance of 20
    assert check.evaluate_rate('odom', jitter, 20.0).status == check.PASS
    result = check.evaluate_rate('battery', [3.0], 1.0)
    assert (result.status, result.detail) == (check.FAIL, '1 message(s), need >= 1 Hz')


def test_type_check():
    ok = check.evaluate_type('odom type', ['nav_msgs/msg/Odometry'], 'nav_msgs/msg/Odometry', True)
    assert ok.status == check.PASS
    assert check.evaluate_type('odom type', None, 'x', True) == check.Result(
        'odom type', 'FAIL', 'missing'
    )
    assert check.evaluate_type('imu type', [], 'x', False).status == check.SKIP
    wrong = check.evaluate_type(
        'odom type', ['geometry_msgs/msg/Twist'], 'nav_msgs/msg/Odometry', False
    )
    assert wrong.status == check.FAIL and 'need nav_msgs/msg/Odometry' in wrong.detail


def test_diagnostics_keys():
    full = {'connected': 'true', 'control': 'held', 'mode': 'walk', 'faults': '', 'model': 'L1W'}
    results = check.evaluate_diagnostics('/robot', [('other', {}), ('/robot/driver', full)])
    assert [r.status for r in results] == ['PASS', 'PASS', 'WARN']
    assert results[2].detail == 'missing firmware'
    partial = check.evaluate_diagnostics('robot', [('robot/driver', {'connected': 'false'})])
    assert partial[1] == check.Result('diagnostics keys', 'FAIL', 'missing control, mode, faults')
    none = check.evaluate_diagnostics('robot', [('driver', full)])
    assert none == [check.Result('diagnostics status', 'FAIL', 'no status named robot/driver')]


def test_services_need_trigger_and_dock_with_charge_state():
    trigger = ['std_srvs/srv/Trigger']
    services = {f'/r/{n}': trigger for n in check.REQUIRED_SERVICES}
    assert not check.failed(check.service_checks('r', services, charging=False))
    docking = check.service_checks('r', services, charging=True)
    assert [r.check for r in docking if r.status == 'FAIL'] == ['dock service', 'undock service']
    services['/r/stand_up'] = ['std_srvs/srv/SetBool']
    assert check.failed(check.service_checks('r', services, charging=False))


def test_rest_after_the_zero_command():
    assert check.evaluate_rest([0.0, 0.01], 1.5).status == check.PASS
    assert check.evaluate_rest([0.0, 0.3], 1.5).status == check.FAIL
    assert check.evaluate_rest([], 1.5).status == check.FAIL


def test_table():
    text = check.table([check.Result('odom rate', 'PASS', '50.0 Hz (min 20)')])
    assert text.splitlines() == [
        'check      result  detail',
        '-' * 35,
        'odom rate  PASS    50.0 Hz (min 20)',
    ]


FAKE_DRIVER = """
import sys, rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

rclpy.init()
node = rclpy.create_node('fake_driver', namespace='fake')
moves = []
node.create_subscription(Twist, 'cmd_vel', lambda m: moves.append(m.linear.x), 10)
odom = node.create_publisher(Odometry, 'odom', 10)
battery = node.create_publisher(BatteryState, 'battery', 10)
diagnostics = node.create_publisher(DiagnosticArray, 'diagnostics', 10)
services = sys.argv[1].split(',')
for name in services:
    node.create_service(Trigger, name, lambda req, res: res)

def fast():
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
    odom.publish(msg)

def slow():
    battery.publish(BatteryState())
    keys = {'connected': 'true', 'control': 'held', 'mode': 'stand', 'faults': '',
            'model': 'fake', 'firmware': '1'}
    status = DiagnosticStatus(name='fake/driver',
                              values=[KeyValue(key=k, value=v) for k, v in keys.items()])
    diagnostics.publish(DiagnosticArray(status=[status]))

node.create_timer(0.02, fast)
node.create_timer(1.0, slow)
try:
    rclpy.spin(node)
except Exception:
    pass
"""


def rows(stdout: str) -> dict:
    """Return {check: (status, detail)} from the printed table."""
    found = {}
    for line in stdout.splitlines()[2:]:
        parts = re.split(r'\s{2,}', line.strip(), maxsplit=2)
        if len(parts) >= 2:
            found[parts[0]] = (parts[1], parts[2] if len(parts) == 3 else '')
    return found


def ros_available() -> bool:
    return importlib.util.find_spec('rclpy') is not None


def run_against_fake(tmp_path, services: str) -> subprocess.CompletedProcess:
    env = dict(os.environ, ROS_DOMAIN_ID=str(100 + os.getpid() % 100))
    driver = tmp_path / 'fake_driver.py'
    driver.write_text(FAKE_DRIVER)
    fake = subprocess.Popen([sys.executable, str(driver), services], env=env)
    try:
        time.sleep(1.0)
        return subprocess.run(
            [sys.executable, str(SCRIPT), '--namespace', 'fake', '--timeout', '3'],
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
            check=False,
        )
    finally:
        fake.terminate()
        fake.wait(timeout=10)


@pytest.mark.skipif(not ros_available(), reason='rclpy not found (source ROS)')
def test_a_fake_driver_passes(tmp_path):
    out = run_against_fake(tmp_path, ','.join(check.REQUIRED_SERVICES))
    assert out.returncode == 0, out.stdout + out.stderr
    table = rows(out.stdout)
    assert table['cmd_timeout'][0] == 'PASS' and 'at rest' in table['cmd_timeout'][1]
    assert table['imu type'] == ('SKIP', 'absent')
    assert table['odom rate'][0] == 'PASS'


@pytest.mark.skipif(not ros_available(), reason='rclpy not found (source ROS)')
def test_a_missing_service_fails(tmp_path):
    out = run_against_fake(tmp_path, 'stand_up,sit_down,emergency_stop')
    assert out.returncode == 1, out.stdout + out.stderr
    assert rows(out.stdout)['control_right service'] == ('FAIL', 'missing')
