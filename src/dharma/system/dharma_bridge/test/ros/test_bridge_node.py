"""bridge_node in-process: secrets, discovery, session, test echo, state from the status topics."""

from __future__ import annotations

import json
import math

from geometry_msgs.msg import Twist
import pytest
from rclpy.parameter import Parameter
from rig import KEY_HEX, PASSWORD, free_port, write_secret
from sensor_msgs.msg import BatteryState

from dharma_bridge.bridge_node import BridgeNode
from dharma_bridge.core.elements import decode_json, decode_time
from dharma_bridge.core.secrets import SecretError
from dharma_bridge.core.types import NEGATIVE, Cause, TypeId
from dharma_interfaces.msg import (
    ControlStatus,
    HealthStatus,
    LocalizationStatus,
    NavigationStatus,
    TripStatus,
)


@pytest.mark.parametrize('broken', ['key', 'password', 'mode'])
def test_refuses_to_start_without_both_secrets(ros, tmp_path, broken):
    key = write_secret(tmp_path / 'key', KEY_HEX, 0o644 if broken == 'mode' else 0o600)
    password = write_secret(tmp_path / 'pw', PASSWORD)
    params = [
        Parameter('link.key_file', value='' if broken == 'key' else key),
        Parameter('link.password_file', value='' if broken == 'password' else password),
        Parameter('link.port', value=free_port()),
    ]
    with pytest.raises(SecretError):
        BridgeNode(namespace='/refuse', parameter_overrides=params)


def test_discovery_beacon(rig):
    rig.send(b'{"t":"discover"}')
    (reply,) = rig.receive(until=bool)
    beacon = json.loads(reply)
    assert beacon['t'] == 'beacon' and beacon['name'] == 'R1' and beacon['robot'] == 'go2'
    assert beacon['secured'] is True and beacon['protocol'] == 2 and beacon['in_use_by'] == ''


def test_v1_hello_is_denied_at_most_once_per_second(rig):
    for _ in range(3):
        rig.send(b'{"t":"hello","k":"secret"}')
    replies = rig.receive(0.5)
    assert [json.loads(r) for r in replies] == [{'t': 'denied'}]


def test_session_welcome(rig):
    _, welcome = rig.connect()
    assert welcome == {
        'name': 'R1',
        'robot': 'go2',
        'commands': welcome['commands'],
        'robot_commands': [],
        'limits': [1.0, 0.5, 1.5],
        'cameras': [],
        'layers': ['lidar', 'field'],  # no map: the odometry is not FAST-LIO
        'controllers': [],
        'controller': '',
        'version': welcome['version'],
    }
    assert welcome['version'].startswith('dharma_bridge ')
    rig.send(b'{"t":"discover"}')
    beacon = json.loads(rig.receive(until=lambda d: any(x[:1] == b'{' for x in d))[-1])
    assert beacon['in_use_by'] == 'pad'


def test_wrong_password_is_denied(rig):
    pad = rig.handheld()
    rig.send(pad.startdt())
    assert pad.accept(rig.receive(until=bool)[0])
    rig.send(pad.session_open('guess'))
    answer = rig.expect(pad, TypeId.C_SO_NA_1)
    assert answer.negative and decode_json(answer.element) == {'reason': 'denied'}


def test_test_is_echoed(rig):
    pad, _ = rig.connect()
    rig.send(pad.test(1796342400123))
    echo = rig.expect(pad, TypeId.C_TS_NA_1)
    assert echo.cause == Cause.ACTIVATION_CON and decode_time(echo.element) == 1796342400123


def test_unknown_command_fails(rig):
    pad, _ = rig.connect()
    rig.send(pad.command(5, 'fly'))
    answer = rig.expect(pad, TypeId.C_NC_NA_1)
    assert answer.cause == Cause.ACTIVATION_TERM | NEGATIVE
    assert decode_json(answer.element) == {'id': 5, 'msg': 'unknown command'}


def test_state_without_inputs_reports_no_control_status(rig):
    pad, _ = rig.connect()
    state = rig.state(pad)
    assert state['mode'] == 'auto' and state['nav'] == 'NAV_INACTIVE'
    assert 'no control status' in state['health']['issues']


def test_state_from_the_status_topics(rig):
    pad, _ = rig.connect()
    rig.control.publish(
        ControlStatus(
            mode=ControlStatus.MODE_REMOTE,
            remote_source='handheld',
            estop=True,
            estop_reasons=['handheld'],
            armed=False,
            field=ControlStatus.FIELD_BLIND,
        )
    )
    rig.nav.publish(NavigationStatus(state=NavigationStatus.FOLLOWING, count=4, message='go'))
    rig.localization.publish(
        LocalizationStatus(
            state=LocalizationStatus.LOCALIZED,
            source='tag:gate',
            message='corrected from tag:gate',
        )
    )
    rig.health.publish(HealthStatus(level=HealthStatus.WARN, issues=['lidar slow']))
    rig.trip.publish(TripStatus(distance=12.5, moving_sec=30.0, speed=0.4, average=0.4))
    rig.battery.publish(
        BatteryState(percentage=0.875, voltage=24.0, current=math.nan, temperature=math.nan)
    )
    rig.cmd.publish(Twist())
    state = rig.state(pad, where=lambda s: 'battery' in s and 'trip' in s and 'cmd' in s)
    assert state['mode'] == 'remote' and state['estop'] is True and state['armed'] is False
    assert state['estop_reasons'] == ['handheld'] and state['field'] == 'stale'
    assert state['nav'] == 'FOLLOWING' and state['nav_msg'] == 'go'
    assert state['localization'] == 'tag:gate' and state['loc_msg'] == 'corrected from tag:gate'
    health = state['health']  # and the figures of this computer (test_load.py)
    assert (health['ok'], health['issues']) == (False, ['lidar slow'])
    assert state['battery'] == {'pct': 87.5, 'v': 24.0}
    assert state['trip']['m'] == 12.5 and state['cmd'] == [0.0, 0.0, 0.0]


def test_stale_control_status_is_an_issue(rig):
    pad, _ = rig.connect()
    rig.control.publish(ControlStatus(mode=ControlStatus.MODE_AUTO, docking_source='docking'))
    shown = rig.state(pad, where=lambda s: 'control status stale' not in s['health']['issues'])
    assert shown['docking_source'] == 'docking'
    stale = 'control status stale'
    state = rig.state(pad, where=lambda s: stale in s['health']['issues'], timeout=3.0)
    assert state['health']['ok'] is False and state['control'] == 'stale'


def test_beacon_with_a_stale_status_says_auto(rig):
    remote = ControlStatus(mode=ControlStatus.MODE_REMOTE, remote_source='handheld')
    rig.control.publish(remote)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s['mode'] == 'remote')
    rig.state(pad, where=lambda s: s['control'] == 'stale', timeout=3.0)
    rig.send(b'{"t":"discover"}')
    beacon = json.loads(rig.receive(until=lambda d: any(x[:1] == b'{' for x in d))[-1])
    assert beacon['mode'] == 'auto'


def test_shutdown_sends_a_stopdt(rig):
    pad, _ = rig.connect()
    rig.node.run_shutdown_hooks()
    assert 'stop' in [pad.open(x) for x in rig.receive(1.0)]
