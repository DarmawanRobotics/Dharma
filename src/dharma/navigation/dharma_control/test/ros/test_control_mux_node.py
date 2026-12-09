"""In-process tests of control_mux_node: forwarding, e-stop, re-arm, field, fail-safe."""

from __future__ import annotations

import math
import time

from conftest import N, twist
import pytest
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String

from dharma_interfaces.msg import ControlStatus, HealthStatus
from dharma_utils.testing import wait_for

MOVE = twist(0.3)


def moving(msgs) -> list:
    return [m for m in msgs if abs(m.linear.x) > 1e-6 or abs(m.angular.z) > 1e-6]


def drive(rig, pub, msg=MOVE, seconds: float = 0.3) -> list:
    start = len(rig.out.messages)
    rig.stream(pub, msg, seconds)
    time.sleep(0.05)
    return rig.outputs_since(start)


def rearm(rig, pub, timeout: float = 3.0):
    """Send neutral commands until the active source may drive again (rearm_neutral_count)."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rig.stream(pub, twist(), 0.1)
        if rig.last_status().armed:
            return
    raise AssertionError('neutral commands did not re-arm the source')


def test_rig_delivers_every_scan_in_time(make_rig):
    """The rig itself: 10 Hz scans reach the mux well inside scan_timeout_sec (0.5 s)."""
    rig = make_rig()
    scans = rig.mux._gate.scan
    worst, end = 0.0, time.monotonic() + 3.0
    while time.monotonic() < end:
        rig.stream(rig.nav, MOVE, 0.1)
        worst = max(worst, time.monotonic() - scans._received)
    assert worst < 0.3, f'a scan reached the mux {worst:.2f} s after the one before'


def test_auto_forwards_navigation_and_status_reports(make_rig):
    rig = make_rig()
    out = drive(rig, rig.nav)
    assert out and out[-1].linear.x == pytest.approx(0.3)
    status = rig.last_status()
    assert status.mode == ControlStatus.MODE_AUTO and not status.estop
    assert status.header.frame_id == 'base_link'
    assert not moving(drive(rig, rig.remote['handheld']))  # REMOTE sources are ignored


def test_estop_service_holds_zero_and_release_needs_rearm(make_rig):
    """Findings B3 / #3: Trigger services; release does not forward the held command."""
    rig = make_rig()
    reply = rig.call(rig.engage)
    assert reply.success and rig.wait_status(lambda s: s.estop and not s.armed)
    assert rig.last_status().estop_reasons == ['service']
    out = drive(rig, rig.nav, seconds=0.5)
    assert len(out) >= 4 and not moving(out)  # hold stream at estop_hold_hz, nothing else
    assert rig.call(rig.release).success
    assert rig.wait_status(lambda s: not s.estop and not s.armed)
    assert not moving(drive(rig, rig.nav, seconds=0.6))  # navigation still pushing: no motion
    time.sleep(0.7)  # navigation silent for nav_timeout_sec: re-armed
    assert rig.wait_status(lambda s: s.armed)
    assert moving(drive(rig, rig.nav))


def test_estop_request_topic_appends_reasons(make_rig):
    """Finding #14: reasons are appended (oldest first) and published at once."""
    rig = make_rig()
    rig.request.publish(String(data='bumper'))
    assert rig.wait_status(lambda s: list(s.estop_reasons) == ['bumper'])
    rig.request.publish(String(data='fleet'))
    rig.request.publish(String(data='bumper'))
    assert rig.wait_status(lambda s: list(s.estop_reasons) == ['bumper', 'fleet'])


def test_hardware_estop_blocks_release(make_rig):
    """Finding C2: control/hw_estop engages; release is refused while it is pressed."""
    rig = make_rig(hw_estop_timeout_sec=5.0)  # the button here, not the signal timeout
    assert wait_for(lambda: rig.hw.get_subscription_count() > 0, 3.0)
    rig.hw.publish(Bool(data=True))
    assert rig.wait_status(lambda s: s.estop and 'hardware e-stop' in s.estop_reasons)
    reply = rig.call(rig.release)
    assert not reply.success and rig.last_status().estop
    rig.hw.publish(Bool(data=False))
    time.sleep(0.2)
    assert rig.last_status().estop  # the button alone never releases
    assert rig.call(rig.release).success
    assert rig.wait_status(lambda s: not s.estop)


def test_silent_hardware_estop_engages(make_rig):
    """S3: a hardware e-stop publisher that goes silent engages the e-stop."""
    rig = make_rig(hw_estop_timeout_sec=0.3)
    rig.hw.publish(Bool(data=False))
    time.sleep(0.1)
    assert not rig.last_status().estop
    assert rig.wait_status(lambda s: 'hardware e-stop signal lost' in s.estop_reasons, 2.0)
    assert not moving(drive(rig, rig.nav))
    required = make_rig(ready=False, use_hw_estop=True, hw_estop_timeout_sec=0.3)
    assert wait_for(lambda: required.status.last is not None, 3.0)
    assert required.wait_status(lambda s: 'hardware e-stop signal lost' in s.estop_reasons)


def test_remote_sources_and_set_mode(make_rig):
    """Findings #8 / #13: one topic per source; same mode again injects no zero."""
    rig = make_rig()
    assert rig.mode('remote', 'dashboard').success
    assert rig.wait_status(lambda s: s.mode == ControlStatus.MODE_REMOTE)
    assert rig.last_status().remote_source == 'dashboard'
    assert not rig.mode('remote', 'joystick').success
    assert not rig.mode('manual').success
    assert not moving(drive(rig, rig.remote['dashboard']))  # held while switching: re-arm first
    rearm(rig, rig.remote['dashboard'])
    assert not moving(drive(rig, rig.remote['handheld']))
    assert not moving(drive(rig, rig.nav))
    start = len(rig.out.messages)
    for _ in range(5):
        rig.remote['dashboard'].publish(MOVE)
        assert rig.mode('remote', 'dashboard').success  # no-op, no zero in between
        time.sleep(0.03)
    time.sleep(0.05)
    out = rig.outputs_since(start)
    assert len(out) >= 5 and all(m.linear.x > 0.0 for m in out[:5])


def test_watchdog_zeroes_a_silent_source(make_rig):
    rig = make_rig()
    drive(rig, rig.nav)
    time.sleep(0.8)
    out = rig.out.messages
    last_move = max(i for i, m in enumerate(out) if m.linear.x > 0.0)
    after = out[last_move + 1 :]
    assert len(after) == 1 and not moving(after)  # exactly one zero once navigation is silent


def test_field_stops_navigation_toward_an_obstacle_and_reports_it(make_rig):
    rig = make_rig()
    rig.ranges[N // 2] = 0.5  # straight ahead
    time.sleep(0.3)
    out = drive(rig, rig.nav)
    assert out and out[-1].linear.x == 0.0
    assert rig.last_status().field == ControlStatus.FIELD_STOP
    out = drive(rig, rig.nav, twist(-0.3))
    assert out[-1].linear.x == pytest.approx(-0.3)


def test_field_limits_rotation_beside_an_obstacle(make_rig):
    """Finding C1: turning in place toward a near obstacle is limited."""
    rig = make_rig()
    rig.ranges[N // 2 + 9] = 0.47  # 45 deg left, inside the swept ring
    time.sleep(0.3)
    out = drive(rig, rig.nav, twist(wz=1.0))
    assert out and abs(out[-1].angular.z) < 1.0


def test_field_on_in_remote_by_default(make_rig):
    """Finding N3: REMOTE is limited by the field too (remote_margin)."""
    rig = make_rig()
    rig.ranges[N // 2] = 0.5
    rig.mode('remote', 'handheld')
    rearm(rig, rig.remote['handheld'])
    out = drive(rig, rig.remote['handheld'])
    assert out and out[-1].linear.x == 0.0


def test_blind_scan_stops_auto_and_creeps_remote(make_rig):
    """Finding B1: an all-zero scan is blind, never clear (S9 in REMOTE: remote_unseen_hold)."""
    rig = make_rig(**{'field.remote_unseen_hold': True})
    rig.ranges = [0.0] * N
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_BLIND)
    assert not moving(drive(rig, rig.nav))
    rig.mode('remote', 'handheld')
    rearm(rig, rig.remote['handheld'])
    out = drive(rig, rig.remote['handheld'], twist(0.5, wz=0.5))
    assert out and not moving(out[-1:])  # S9: sees no side, so it neither drives nor turns
    rig.ranges = [4.0 if abs(i + 0.5 - N / 2) < N * 100 / 360 else math.nan for i in range(N)]
    time.sleep(0.3)  # the rear LiDAR is silent: its sectors have no data
    out = drive(rig, rig.remote['handheld'], twist(0.5))
    assert out and out[-1].linear.x == pytest.approx(0.15, abs=1e-3)  # creeps toward the front
    out = drive(rig, rig.remote['handheld'], twist(-0.5))
    assert out and out[-1].linear.x == 0.0  # not toward the side it cannot see
    out = drive(rig, rig.remote['handheld'], twist(0.0, wz=0.5))
    assert out and out[-1].angular.z == 0.0  # turning swings a rear corner into the blind side
    rig.ranges = [4.0] * N
    rig.ranges[N // 2] = 0.0  # one blocked sector straight ahead
    time.sleep(0.3)
    out = drive(rig, rig.remote['handheld'], twist(0.5))
    assert out and out[-1].linear.x == 0.0  # an obstacle at the robot ahead
    out = drive(rig, rig.remote['handheld'], twist(-0.5))
    assert out and out[-1].linear.x == pytest.approx(-0.15, abs=1e-3)


def test_invalid_or_stale_scan_is_stale(make_rig):
    """Finding #7: wrong frame or no scan -> STALE: AUTO does not move, nor REMOTE with S9."""
    rig = make_rig(**{'field.remote_unseen_hold': True})
    rig.frame = 'livox_frame'
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_STALE)
    assert not moving(drive(rig, rig.nav))
    rig.frame = 'base_link'
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_CLEAR)
    rig.scanning = False
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_STALE)
    rig.mode('remote', 'handheld')
    rearm(rig, rig.remote['handheld'])
    out = drive(rig, rig.remote['handheld'], twist(0.5, wz=0.5))
    assert out and not moving(out[-1:])  # S9: every side counts as blocked


def test_remote_drives_on_through_a_blind_or_stale_scan(make_rig):
    """Owner: REMOTE is never frozen by a scan without data, only slowed (the operator watches)."""
    rig = make_rig()
    rig.ranges = [0.0] * N
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_BLIND)
    assert not moving(drive(rig, rig.nav))  # AUTO still holds
    rig.mode('remote', 'handheld')
    rearm(rig, rig.remote['handheld'])
    out = drive(rig, rig.remote['handheld'], twist(0.5))
    assert out and out[-1].linear.x == pytest.approx(0.15, abs=1e-3)
    rig.scanning = False
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_STALE)
    out = drive(rig, rig.remote['handheld'], twist(-0.5))
    assert out and out[-1].linear.x == pytest.approx(-0.15, abs=1e-3)


def test_non_finite_and_envelope(make_rig):
    """Finding #5: NaN is zero; over-limit commands are scaled keeping the heading."""
    rig = make_rig(**{'robot.limits.max_vx': 1.0, 'robot.limits.max_vy': 0.5})
    out = drive(rig, rig.nav, twist(float('nan')))
    assert out and not moving(out)
    msg = twist(0.3)
    msg.angular.y = float('inf')
    assert not moving(drive(rig, rig.nav, msg))
    out = drive(rig, rig.nav, twist(2.0, 1.0))
    assert out[-1].linear.x == pytest.approx(1.0) and out[-1].linear.y == pytest.approx(0.5)


def test_health_limit_scales_commands(make_rig):
    rig = make_rig(use_health_limit=True)
    assert wait_for(lambda: rig.health.get_subscription_count() > 0, 3.0)
    rig.health.publish(HealthStatus(speed_scale=0.5))
    time.sleep(0.2)
    out = drive(rig, rig.nav, twist(0.4))
    assert out[-1].linear.x == pytest.approx(0.2)
    assert rig.last_status().speed_scale == pytest.approx(0.5)


def test_missing_or_silent_health_stops_navigation(make_rig):
    """S2: with use_health_limit, no health/status yet or a silent one stops the robot."""
    rig = make_rig(use_health_limit=True, health_timeout_sec=0.5)
    assert wait_for(lambda: rig.health.get_subscription_count() > 0, 3.0)
    assert not moving(drive(rig, rig.nav))  # no health status yet
    assert rig.wait_status(lambda s: s.speed_scale == 0.0)
    rig.health.publish(HealthStatus(speed_scale=1.0))
    assert moving(drive(rig, rig.nav, seconds=0.2))
    time.sleep(0.6)  # the health monitor died: silent longer than health_timeout_sec
    out = drive(rig, rig.nav)
    assert out and out[-1].linear.x == 0.0
    assert rig.wait_status(lambda s: s.speed_scale == 0.0)


def test_safety_parameters_are_read_only(make_rig):
    """Finding #5: parameters are not silently ignored at runtime: sets are refused."""
    rig = make_rig()
    for name, value in (('nav_timeout_sec', 2.0), ('field.min_speed', 0.1)):
        result = rig.mux.set_parameters([Parameter(name, value=value)])[0]
        assert not result.successful
    result = rig.mux.set_parameters([Parameter('robot.limits.max_vx', value=3.0)])[0]
    assert not result.successful


def test_field_sizes_change_while_running(make_rig):
    """The field's sizes are changeable (the app's field_size): accepted and applied at once."""
    rig = make_rig()
    result = rig.mux.set_parameters([Parameter('field.lateral_margin', value=0.2)])[0]
    assert result.successful
    assert rig.mux._gate.field.config.lateral_margin == pytest.approx(0.2)
    assert rig.mux._gate.field.arc.lateral_margin == pytest.approx(0.2)
    result = rig.mux.set_parameters([Parameter('field.margin', value=-0.1)])[0]
    assert not result.successful  # out of range: refused, the old value stays


@pytest.mark.parametrize(
    'params',
    [
        {'robot.limits.max_decel': 0.0},
        {'nav_timeout_sec': 0.0},
        {'hw_estop_timeout_sec': 0.0},
        {'field.margin': -0.1},
        {'robot.limits.max_wz': float('nan')},
        {'remote_sources': ['bad name']},
    ],
)
def test_bad_values_refuse_to_start(make_rig, params):
    """Finding #5: decel 0, zero timeouts, negative margins and NaN limits are rejected."""
    with pytest.raises(Exception):  # noqa: B017
        make_rig(ready=False, **params)


def test_callback_error_engages_the_estop(make_rig):
    """Fail-safe: an exception in a callback engages the e-stop with 'internal error'."""
    rig = make_rig()

    def broken(*_):
        raise RuntimeError('boom')

    rig.mux._gate.apply = broken
    out = drive(rig, rig.nav)
    assert out and not moving(out)
    assert rig.wait_status(lambda s: s.estop and 'internal error' in s.estop_reasons)


def test_shutdown_hook_publishes_zeros(make_rig):
    rig = make_rig()
    drive(rig, rig.nav)
    start = len(rig.out.messages)
    rig.mux.run_shutdown_hooks()
    assert wait_for(lambda: len(rig.out.messages) - start >= 3, 2.0)
    assert not moving(rig.outputs_since(start))


def test_watchdog_and_hold_run_on_steady_time_with_sim_time(make_rig):
    """Finding #4: use_sim_time with a stopped /clock must not disable the watchdog or hold."""
    rig = make_rig(ready=False, use_sim_time=True, **{'field.in_remote': False})  # S9: capped
    assert wait_for(lambda: rig.remote['handheld'].get_subscription_count() > 0, 5.0)
    assert rig.mode('remote', 'handheld').success  # scan stamps are "future" for sim time 0
    assert rig.wait_status(lambda s: s.field == ControlStatus.FIELD_STALE)
    rearm(rig, rig.remote['handheld'])
    out = drive(rig, rig.remote['handheld'], twist(wz=0.5))
    assert out and out[-1].angular.z > 0.0  # turns at a creep: stale scan, REMOTE only capped
    start = len(rig.out.messages)
    time.sleep(0.6)
    after = rig.outputs_since(start)
    zeros = [i for i, msg in enumerate(after) if not moving([msg])]
    # one zero after remote_timeout_sec, nothing after it (a creep command still in flight may
    # arrive first)
    assert zeros == [len(after) - 1]
    rig.call(rig.engage)
    start = len(rig.out.messages)
    time.sleep(0.5)
    assert len(rig.outputs_since(start)) >= 4  # hold stream at estop_hold_hz
