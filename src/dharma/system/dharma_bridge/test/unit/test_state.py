"""State, welcome and beacon JSON from plain snapshots, in the words the app reads."""

from __future__ import annotations

import math

import pytest

from dharma_bridge.core.state import (
    Battery,
    ControlView,
    HealthView,
    NavView,
    Snapshot,
    beacon_json,
    nav_word,
    state_json,
    welcome_json,
)

CONTROL = ControlView('remote', 'handheld', False, (), True, 'clear')


def test_minimal_state_without_inputs():
    state = state_json(Snapshot(seq=7, source='handheld'))
    assert state['seq'] == 7 and state['mode'] == 'auto' and state['estop'] is False
    assert state['nav'] == 'NAV_INACTIVE' and state['localization'] == 'none'
    assert state['health']['ok'] is False
    assert 'no control status' in state['health']['issues']


def test_unknown_control_has_the_same_keys():
    unknown = state_json(Snapshot(seq=7, source='handheld'))
    known = state_json(Snapshot(seq=7, source='handheld', control=CONTROL))
    assert unknown.keys() == known.keys()
    assert unknown['control'] == 'unknown' and unknown['estop'] is False
    assert unknown['field'] == 'stale' and unknown['estop_reasons'] == []


def test_control_marker():
    assert state_json(Snapshot(1, 'handheld', control=CONTROL))['control'] == 'ok'
    stale = Snapshot(1, 'handheld', control=CONTROL, control_stale=True)
    assert state_json(stale)['control'] == 'stale' and state_json(stale)['mode'] == 'remote'


def test_remote_only_for_the_own_source():
    own = state_json(Snapshot(1, 'handheld', control=CONTROL))
    assert own['mode'] == 'remote' and own['remote_source'] == 'handheld' and own['armed']
    other = ControlView('remote', 'dashboard', False, (), False, 'clear')
    shown = state_json(Snapshot(1, 'handheld', control=other))
    assert shown['mode'] == 'auto' and shown['remote_source'] == 'dashboard'
    assert shown['armed'] is False


def test_estop_and_reasons():
    view = ControlView('auto', '', True, ('handheld', 'service'), False, 'off')
    state = state_json(Snapshot(1, 'handheld', control=view))
    assert state['estop'] is True and state['estop_reasons'] == ['handheld', 'service']


def test_docking_source_while_docking_drives():
    view = ControlView('auto', '', False, (), True, 'clear', docking_source='docking')
    assert state_json(Snapshot(1, 'handheld', control=view))['docking_source'] == 'docking'
    assert state_json(Snapshot(1, 'handheld', control=CONTROL))['docking_source'] == ''
    assert state_json(Snapshot(1, 'handheld'))['docking_source'] == ''


@pytest.mark.parametrize(
    ('field', 'word'),
    [
        ('off', 'off'),
        ('clear', 'clear'),
        ('limited', 'limited'),
        ('stop', 'stop'),
        ('stale', 'stale'),
        ('blind', 'stale'),
    ],
)
def test_field_words(field, word):
    view = ControlView('auto', '', False, (), True, field)
    assert state_json(Snapshot(1, 'handheld', control=view))['field'] == word


@pytest.mark.parametrize(
    ('state', 'count', 'word'),
    [
        ('INACTIVE', 0, 'NO_PATH'),
        ('INACTIVE', 5, 'NAV_INACTIVE'),
        ('FOLLOWING', 5, 'FOLLOWING'),
        ('PAUSED', 5, 'PAUSED'),
    ],
)
def test_nav_words(state, count, word):
    assert nav_word(NavView(state, count, '')) == word


def test_nav_message():
    state = state_json(Snapshot(1, 'handheld', nav=NavView('BLOCKED', 3, 'obstacle')))
    assert (state['nav'], state['nav_msg']) == ('BLOCKED', 'obstacle')


@pytest.mark.parametrize(
    ('state', 'source', 'word'),
    [
        ('none', '', 'none'),
        ('localized', 'tag:gate', 'tag:gate'),
        ('localized', 'origin', 'origin'),
        ('uncertain', 'scan_match', 'scan_match'),
        ('localized', 'pose_estimate', 'Pose Estimate'),
        ('localized', '', 'localized'),
    ],
)
def test_localization_words(state, source, word):
    from dharma_bridge.core.state import LocalizationView

    view = LocalizationView(state, source)
    assert state_json(Snapshot(1, 'handheld', localization=view))['localization'] == word


def test_pose_battery_cmd():
    state = state_json(
        Snapshot(
            1,
            'handheld',
            control=CONTROL,
            pose=(1.23456, -2.0, 0.5),
            battery=Battery(87.5, 24.1, math.nan, None),
            cmd=(0.1, 0.0, -0.2),
        )
    )
    assert state['pose'] == [1.235, -2.0, 0.5]
    assert state['battery'] == {'pct': 87.5, 'v': 24.1}
    assert state['cmd'] == [0.1, 0.0, -0.2]


def test_health_issues_of_the_bridge_come_first():
    health = HealthView(True, ('lidar slow',), cpu=12.0)
    state = state_json(Snapshot(1, 'handheld', control=CONTROL, health=health, issues=('x',)))
    assert state['health'] == {'ok': False, 'issues': ['x', 'lidar slow'], 'cpu': 12.0}


def test_speed_trip_recording():
    from dharma_bridge.core.state import Speed, Trip

    state = state_json(
        Snapshot(
            1,
            'handheld',
            control=CONTROL,
            speed=Speed(0.5, 0.1, 0.8),
            trip=Trip(12.5, 30.0, 0.4, 0.42, 0.9, 1700000000.0),
            recording=True,
        )
    )
    assert state['speed'] == {'target': 0.5, 'min': 0.1, 'max': 0.8}
    assert state['trip'] == {
        'm': 12.5,
        's': 30.0,
        'v': 0.4,
        'avg': 0.42,
        'max': 0.9,
        'since': 1700000000.0,
    }
    assert state['recording'] is True


def test_welcome_has_no_video():
    welcome = welcome_json('R1', 'go2', ['estop', 'set_mode'], [], (1.0, 0.5, 1.5), '0.2.0')
    assert welcome == {
        'name': 'R1',
        'robot': 'go2',
        'commands': ['estop', 'set_mode'],
        'robot_commands': [],
        'limits': [1.0, 0.5, 1.5],
        'cameras': [],
        'version': '0.2.0',
    }


def test_beacon():
    beacon = beacon_json('R1', 'go2', 'pad', 'auto', 87.6)
    assert beacon == {
        't': 'beacon',
        'name': 'R1',
        'secured': True,
        'in_use_by': 'pad',
        'mode': 'auto',
        'battery': 88,
        'robot': 'go2',
        'protocol': 2,
    }
    assert 'battery' not in beacon_json('R1', 'go2', '', 'auto', None)
