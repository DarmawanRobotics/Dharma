"""State, welcome and beacon JSON from plain snapshots, in the words the app reads."""

from __future__ import annotations

import math

import pytest

from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.state import (
    FIELD_WORDS,
    Battery,
    ControlView,
    HealthView,
    Load,
    NavView,
    Snapshot,
    beacon_json,
    nav_word,
    state_json,
    welcome_json,
)
from dharma_bridge.core.video import video_offer

CONTROL = ControlView('remote', 'handheld', False, (), True, 'clear')


def test_minimal_state_without_inputs():
    state = state_json(Snapshot(seq=7, source='handheld'))
    assert state['seq'] == 7 and state['mode'] == 'auto' and state['estop'] is False
    assert state['nav'] == 'NAV_INACTIVE' and state['localization'] == 'none'
    assert state['loc_msg'] == ''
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


@pytest.mark.parametrize('field', ['clear', 'limited', 'stop', 'blind'])
def test_field_off_while_the_robots_charge_task_runs(field):
    view = ControlView('auto', '', False, (), True, field)
    state = state_json(Snapshot(1, 'handheld', control=view, charge='docking'))
    assert (state['field'], state['charge']) == ('off', 'docking')
    assert state_json(Snapshot(1, 'handheld', charge='charging'))['field'] == 'off'
    idle = state_json(Snapshot(1, 'handheld', control=view, charge='idle'))
    assert (idle['field'], idle['charge']) == (FIELD_WORDS.get(field, field), 'idle')
    assert 'charge' not in state_json(Snapshot(1, 'handheld', control=view))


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
        ('localized', 'dock', 'Dock'),
        ('localized', 'dock_origin', 'Dock origin'),
        ('localized', 'carried_over', 'Carried over'),
        ('uncertain', 'carried_over', 'Carried over'),
        ('none', 'dock', 'none'),
        ('localized', '', 'localized'),
    ],
)
def test_localization_words(state, source, word):
    from dharma_bridge.core.state import LocalizationView

    view = LocalizationView(state, source)
    assert state_json(Snapshot(1, 'handheld', localization=view))['localization'] == word


def test_the_localization_message_goes_along():
    """Why the robot is not localized, what the start waits for: the app shows it as it is."""
    from dharma_bridge.core.state import LocalizationView

    why = 'not localized: lab has a docked pose and the robot is not on its dock: dock it'
    state = state_json(Snapshot(1, 'handheld', localization=LocalizationView('none', '', why)))
    assert (state['localization'], state['loc_msg']) == ('none', why)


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
    health = HealthView(True, ('lidar slow',))
    state = state_json(Snapshot(1, 'handheld', control=CONTROL, health=health, issues=('x',)))
    assert state['health'] == {'ok': False, 'issues': ['x', 'lidar slow']}


def test_health_carries_the_computer_load_to_one_decimal():
    """The keys of the app's SystemLoad.fromJson: cpu, gpu, ram (%), ram_used, ram_total, temp."""
    load = Load(81.3953, 0.0, 15.7228, 2.40917, 15.32279, 49.0)
    health = HealthView(True, ())
    state = state_json(Snapshot(1, 'handheld', control=CONTROL, health=health, load=load))
    assert state['health'] == {
        'ok': True,
        'issues': [],
        'cpu': 81.4,
        'gpu': 0.0,
        'ram': 15.7,
        'ram_used': 2.4,
        'ram_total': 15.3,
        'temp': 49.0,
    }


def test_health_leaves_out_a_figure_that_is_not_known():
    load = Load(cpu=None, gpu=math.nan, ram=50.04, ram_used=math.inf, ram_total=16.0)
    state = state_json(Snapshot(1, 'handheld', control=CONTROL, load=load))
    assert state['health'] == {'ok': False, 'issues': [], 'ram': 50.0, 'ram_total': 16.0}
    text = encode_json(state).decode()
    assert 'NaN' not in text and 'Infinity' not in text
    unknown = state_json(Snapshot(1, 'handheld', control=CONTROL, load=Load()))
    assert unknown['health'] == {'ok': False, 'issues': []}


def test_health_without_a_load_sample_has_no_figures():
    health = state_json(Snapshot(1, 'handheld', control=CONTROL))['health']
    assert health == {'ok': False, 'issues': []}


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


def test_welcome_without_video_host():
    welcome = welcome_json('R1', 'go2', ['estop', 'set_mode'], [], (1.0, 0.5, 1.5), '0.2.0')
    assert welcome == {
        'name': 'R1',
        'robot': 'go2',
        'commands': ['estop', 'set_mode'],
        'robot_commands': [],
        'limits': [1.0, 0.5, 1.5],
        'cameras': [],
        'layers': [],
        'controllers': [],
        'controller': '',
        'version': '0.2.0',
    }
    assert 'video' not in welcome


S10_CAMERAS = ('front', 'rear', 'left', 'right')
S10_PATHS = ('video4', 'video0', 'video2', 'video6')


def test_welcome_with_video_that_needs_no_credentials():
    video = video_offer('10.21.33.103', 8889, S10_CAMERAS, S10_PATHS)
    welcome = welcome_json('S10', 's10', [], [], (1, 0, 1), '0.5.0', S10_CAMERAS, video)
    assert welcome['cameras'] == ['front', 'rear', 'left', 'right']
    assert welcome['video'] == {
        'host': '10.21.33.103',
        'port': 8889,
        'path': 'video4',
        'paths': {'front': 'video4', 'rear': 'video0', 'left': 'video2', 'right': 'video6'},
        'auth': 'none',
    }


def test_welcome_with_video_credentials():
    video = video_offer('cams.local', 8890, ('front',), ('robot/front',), 'viewer', 's3cret')
    welcome = welcome_json('S10', 's10', [], [], (1, 0, 1), '0.5.0', ('front',), video)
    assert welcome['video'] == {
        'host': 'cams.local',
        'port': 8890,
        'path': 'robot/front',
        'paths': {'front': 'robot/front'},
        'user': 'viewer',
        'token': 's3cret',
    }
    assert 'auth' not in welcome['video']


def test_no_video_offer_without_host_or_camera():
    assert video_offer('', 8889, S10_CAMERAS, S10_PATHS) is None
    assert video_offer('10.21.33.103', 8889, (), ()) is None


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


def test_welcome_lists_the_layers_and_the_state_reports_them():
    welcome = welcome_json('R1', 's10', [], [], (1.0, 0.0, 1.0), 'v', layers=['lidar', 'field'])
    assert welcome['layers'] == ['lidar', 'field']
    layers = {'lidar': {'state': 'ok'}, 'map': {'state': 'unavailable', 'reason': 'x'}}
    assert state_json(Snapshot(1, 'handheld', layers=layers))['layers'] == layers
    assert 'layers' not in state_json(Snapshot(1, 'handheld'))
