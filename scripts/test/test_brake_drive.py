"""scripts/brake_test.py drive: no motion without Odometry, zeros on every way out (fake ROS)."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('brake_drive', ROOT / 'scripts' / 'brake_test.py')
brake = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = brake
SPEC.loader.exec_module(brake)


class Twist:
    """geometry_msgs/Twist with the two fields drive uses."""

    def __init__(self):
        self.linear = SimpleNamespace(x=0.0)
        self.angular = SimpleNamespace(z=0.0)


class World:
    """rclpy, a node and a clock in one: spin_once moves time and runs the timer and odom."""

    def __init__(self, odom_until=None, interrupt_at=None):
        self.time, self.ok_flag, self.shut = 0.0, False, False
        self.odom_until, self.interrupt_at = odom_until, interrupt_at
        self.sent, self.timers, self.odom_cb, self.next_odom = [], [], None, 0.0
        self.signal_options = 'unset'

    # rclpy
    def init(self, signal_handler_options='default'):
        self.ok_flag, self.signal_options = True, signal_handler_options

    def ok(self):
        return self.ok_flag

    def shutdown(self):
        assert self.ok_flag, 'shutdown of a context that is already shut down'
        self.ok_flag, self.shut = False, True

    def create_node(self, name):
        return self

    def spin_once(self, node, timeout_sec):
        if self.interrupt_at is not None and self.time >= self.interrupt_at:
            raise KeyboardInterrupt
        self.time = round(self.time + 0.02, 6)
        for timer in self.timers:
            if self.time >= timer['next']:
                timer['next'] += timer['period']
                timer['cb']()
        live = self.odom_until is None or self.time < self.odom_until
        if self.odom_cb and live and self.time >= self.next_odom:
            self.next_odom = self.time + 0.02
            self.odom_cb(SimpleNamespace(twist=SimpleNamespace(twist=Twist())))

    # node
    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.time * 1e9)))

    def create_publisher(self, kind, topic, depth):
        world = self
        return SimpleNamespace(publish=lambda msg: world.sent.append((world.time, msg.linear.x)))

    def create_subscription(self, kind, topic, cb, depth):
        self.odom_cb = cb

    def create_timer(self, period, cb):
        self.timers.append({'period': period, 'cb': cb, 'next': self.time + period})

    def destroy_node(self):
        pass


@pytest.fixture
def world(monkeypatch):
    def install(**kwargs):
        w = World(**kwargs)
        rclpy = ModuleType('rclpy')
        for name in ('init', 'ok', 'shutdown', 'create_node', 'spin_once'):
            setattr(rclpy, name, getattr(w, name))
        signals = ModuleType('rclpy.signals')
        signals.SignalHandlerOptions = SimpleNamespace(NO='no')
        geometry, nav = ModuleType('geometry_msgs.msg'), ModuleType('nav_msgs.msg')
        geometry.Twist, nav.Odometry = Twist, object
        for name, module in [
            ('rclpy', rclpy),
            ('rclpy.signals', signals),
            ('geometry_msgs', ModuleType('geometry_msgs')),
            ('geometry_msgs.msg', geometry),
            ('nav_msgs', ModuleType('nav_msgs')),
            ('nav_msgs.msg', nav),
        ]:
            monkeypatch.setitem(sys.modules, name, module)
        return w

    return install


def args(tmp_path, **extra):
    values = {'speed': 0.5, 'axis': 'linear', 'source': 'dashboard', 'odom': 'odom', 'hold': 3.0}
    values.update(zero_sec=1.0, stop_sec=2.0, out=tmp_path / 'run.csv', **extra)
    return SimpleNamespace(**values)


def moving(world):
    return [t for t, value in world.sent if value != 0.0]


def test_a_run_with_odometry_drives_the_step_and_ends_with_zero(world, tmp_path):
    w = world()
    assert brake.drive(args(tmp_path)) == 0
    assert moving(w) and w.sent[-1][1] == 0.0
    assert w.shut and w.signal_options == 'no'  # Ctrl-C must not shut down before the zero
    t, cmd, _ = brake.read_run(tmp_path / 'run.csv')
    assert len(t) > 100 and cmd.max() == pytest.approx(0.5)


def test_without_odometry_the_robot_never_moves_and_the_run_is_refused(world, tmp_path, capsys):
    w = world(odom_until=0.0)
    assert brake.drive(args(tmp_path, odom='/wrong/odom')) == 1
    assert moving(w) == []
    assert w.time <= brake.ODOM_WAIT_SEC + 0.1
    assert "no nav_msgs/Odometry on '/wrong/odom'" in capsys.readouterr().err
    assert w.shut and (tmp_path / 'run.csv').exists()


def test_odometry_that_stops_during_the_run_aborts_it_with_zeros(world, tmp_path, capsys):
    w = world(odom_until=2.0)
    assert brake.drive(args(tmp_path)) == 1
    assert moving(w) and max(moving(w)) <= 2.0 + brake.ODOM_STALE_SEC + 0.05
    assert w.sent[-1][1] == 0.0 and w.time < 3.0
    assert 'stale' in capsys.readouterr().err
    assert w.shut and (tmp_path / 'run.csv').exists()


def test_ctrl_c_during_the_run_still_sends_zero_writes_the_run_and_shuts_down(world, tmp_path):
    w = world(interrupt_at=2.0)
    with pytest.raises(KeyboardInterrupt):
        brake.drive(args(tmp_path))
    assert moving(w) and w.sent[-1][1] == 0.0
    assert w.shut and (tmp_path / 'run.csv').exists()


def test_the_guide_says_when_drive_refuses_or_aborts():
    text = ' '.join((ROOT / 'docs/guide/Robot-Profile.md').read_text(encoding='utf-8').split())
    for fact in ('no Odometry', f'{brake.ODOM_WAIT_SEC:g} s', 'stale', 'Ctrl-C'):
        assert fact in text, fact
