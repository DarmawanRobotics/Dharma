"""The path controllers in the state, the set_controller refusals and the plan payload."""

from __future__ import annotations

import json
import struct

from dharma_bridge.core.controller import (
    ControllerView,
    controller_fields,
    controller_refusal,
    controller_view,
    plan_payload,
)
from dharma_bridge.core.state import Snapshot, state_json, welcome_json
from dharma_bridge.core.types import BULK, TypeId

NEUPAN = {'solve_ms': 42.04, 'min_distance': 0.3123, 'ok': True}


def info(controller='neupan', status=None, controllers=('holonomic', 'neupan')) -> str:
    body = {'controllers': list(controllers), 'controller': controller, 'status': status}
    return json.dumps(body)


def test_view_of_the_follower_json():
    view = controller_view(info(status=NEUPAN))
    assert view == ControllerView(
        ('holonomic', 'neupan'), 'neupan', {'solve_ms': 42.04, 'min_distance': 0.312, 'ok': True}
    )
    assert controller_view(info('holonomic')).status is None


def test_broken_json_is_no_view():
    for text in ('', 'nope', '[]', '{"controllers": "x", "controller": "a"}',
                 '{"controllers": [1], "controller": "a"}', '{"controllers": []}'):  # fmt: skip
        assert controller_view(text) is None


def test_status_values_stay_plain():
    status = {'ok': False, 'min_distance': None, 'nan': float('nan'), 'list': [1], 'n': 3}
    view = controller_view(json.dumps({'controllers': ['a'], 'controller': 'a', 'status': status}))
    assert view.status == {'ok': False, 'min_distance': None, 'nan': None, 'list': None, 'n': 3.0}
    big = {str(i): i for i in range(50)}
    assert controller_view(info(status=big)).status is None


def test_state_and_welcome_fields():
    view = controller_view(info(status=NEUPAN))
    state = state_json(Snapshot(1, 'handheld', controller=view))
    assert state['controllers'] == ['holonomic', 'neupan'] and state['controller'] == 'neupan'
    assert state['neupan']['ok'] is True and state['neupan']['solve_ms'] == 42.04
    welcome = welcome_json('R1', 's10', [], [], (1.0, 0.4, 1.0), 'v', controller=view)
    assert welcome['controllers'] == ['holonomic', 'neupan'] and welcome['controller'] == 'neupan'
    assert 'neupan' not in welcome
    holonomic = state_json(Snapshot(1, 'handheld', controller=controller_view(info('holonomic'))))
    assert 'neupan' not in holonomic and holonomic['controller'] == 'holonomic'
    unknown = state_json(Snapshot(1, 'handheld'))
    assert unknown['controllers'] == [] and unknown['controller'] == ''


def test_a_status_never_overwrites_the_lists():
    view = ControllerView(('controllers',), 'controllers', {'ok': True})
    assert controller_fields(view) == {'controllers': ['controllers'], 'controller': 'controllers'}
    shift = {'active': True, 'offset': 0.0, 'target': 0.0, 'limit': 0.8}
    view = ControllerView(('path_shift',), 'path_shift', {'ok': True}, shift)
    assert controller_fields(view)['path_shift'] == shift


def test_path_shift_goes_to_the_state_in_plain_values():
    """The app sees whether path shift runs, how far it has shifted the robot and its limit."""
    shift = {'active': True, 'offset': -0.4512, 'target': -0.6, 'limit': 0.8}
    body = json.loads(info('holonomic'))
    view = controller_view(json.dumps({**body, 'path_shift': shift}))
    assert view.path_shift == {'active': True, 'offset': -0.451, 'target': -0.6, 'limit': 0.8}
    state = state_json(Snapshot(1, 'handheld', controller=view))
    assert state['path_shift'] == view.path_shift and 'holonomic' not in state
    odd = {'active': False, 'offset': 'x', 'target': True, 'limit': float('nan')}
    view = controller_view(json.dumps({**body, 'path_shift': odd}))
    assert view.path_shift == {'active': False, 'offset': None, 'target': None, 'limit': None}
    for broken in (None, [], {'offset': 0.2}, {'active': 1}):
        view = controller_view(json.dumps({**body, 'path_shift': broken}))
        assert view.path_shift is None
        assert 'path_shift' not in state_json(Snapshot(1, 'handheld', controller=view))
    welcome = welcome_json('R1', 's10', [], [], (1.0, 0.4, 1.0), 'v', controller=view)
    assert 'path_shift' not in welcome


def test_set_controller_refusals():
    view = controller_view(info('holonomic'))
    assert controller_refusal('neupan', view, 'INACTIVE') is None
    assert controller_refusal('neupan', view, 'GOAL_REACHED') is None
    assert controller_refusal(None, view, None) == 'set_controller needs args.name'
    assert controller_refusal('', view, None) == 'set_controller needs args.name'
    assert controller_refusal('neupan', None, None) == 'the path follower is not running'
    assert 'not installed' in controller_refusal('mppi', view, 'INACTIVE')
    for state in ('FOLLOWING', 'JOINING', 'APPROACHING', 'DWELLING', 'PAUSED', 'BLOCKED'):
        assert controller_refusal('neupan', view, state) == 'a route is running: stop it first'


def test_plan_payload_is_float32_pairs():
    payload = plan_payload([(1.0, 2.5), (-3.25, 0.0), (float('nan'), 1.0)])
    assert payload == struct.pack('<4f', 1.0, 2.5, -3.25, 0.0)
    assert plan_payload([]) == b''
    assert len(plan_payload([(0.0, 0.0)] * 500)) == 200 * 8


def test_plan_type_is_seven_and_bulk():
    assert TypeId.M_NP_NA_1 == 7 and TypeId.M_NP_NA_1 in BULK
