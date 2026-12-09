"""Docking: mark_dock, dock_start, dock_stop, dock_cancel and state.docking with docking_node."""

from __future__ import annotations

import time

from dock_fakes import FakeChargingPoint, FakeDocking
import pytest
from rclpy.parameter import Parameter
from rig import FakeMux, FakeRoutes, Rig
from std_msgs.msg import String

from dharma_bridge.core.elements import decode_json
from dharma_interfaces.msg import DockingStatus, LocalizationStatus
from dharma_utils.ros import LATCHED
from dharma_utils.testing import wait_for

NAMES = ['mark_dock', 'dock_start', 'dock_stop', 'dock_cancel', 'dock_patrol']
S = DockingStatus


def run(rig, pad, cid: int, name: str, args=None) -> dict:
    rig.send(pad.command(cid, name, args))
    done = rig.result(pad, cid)
    return {'ok': not done.negative, **decode_json(done.element)}


def refused(cid: int, msg: str) -> dict:
    return {'ok': False, 'id': cid, 'msg': msg}


def docking_word(rig, pad, word: str) -> dict:
    """Return the first state.docking whose state is word."""
    state = rig.state(pad, where=lambda s: s.get('docking', {}).get('state') == word)
    return state['docking']


@pytest.fixture
def quick(ros, request, tmp_path):
    """A bridge leaving state.docking out 0.6 s after the last docking/status."""
    made = Rig(
        f'd{abs(hash(request.node.name)) % 10**8}',
        tmp_path,
        [Parameter('docking.status_timeout_sec', value=0.6)],
    )
    yield made
    made.close()


def test_not_offered_and_not_reported_without_docking_node(rig):
    pad, welcome = rig.connect()
    assert not set(NAMES) & set(welcome['commands'])
    assert 'docking' not in rig.state(pad)


def test_offered_with_docking_node_and_reported_in_the_apps_words(quick):
    rig = quick
    docking = FakeDocking(rig, hz=10.0)
    assert wait_for(lambda: rig.node._commands.docking.available, 3.0)
    pad, welcome = rig.connect()
    assert [name for name in welcome['commands'] if name in NAMES] == NAMES
    assert docking_word(rig, pad, 'idle') == {'state': 'idle', 'message': '', 'charging': False}
    for state, word in ((S.GOING, 'going'), (S.SEARCHING, 'aligning'), (S.CENTERING, 'aligning'),
                        (S.ALIGNING, 'aligning'), (S.APPROACHING, 'going'),
                        (S.PROGRAM, 'program'), (S.CHARGING, 'program'),
                        (S.UNDOCKING, 'undocking'), (S.FAILED, 'failed')):  # fmt: skip
        docking.set(state, f'state {state}')
        assert docking_word(rig, pad, word)['message'] == f'state {state}'
    docking.set(S.DOCKED, 'docked: charging', charging=True)
    assert docking_word(rig, pad, 'docked') == {
        'state': 'docked', 'message': 'docked: charging', 'charging': True}  # fmt: skip
    docking.publishing = False  # docking_node stopped: no stale words
    assert rig.state(pad, where=lambda s: 'docking' not in s, timeout=3.0)


def test_dock_commands_answer_with_docking_node(rig):
    FakeMux(rig)
    docking = FakeDocking(rig)
    pad, _ = rig.connect()
    docking.answers['dock'] = (False, 'site yard has no charging point: mark_dock sets it')
    no_point = 'site yard has no charging point: mark_dock sets it'
    assert run(rig, pad, 1, 'dock_start') == refused(1, no_point)
    docking.answers['dock'] = (True, 'docking started: going to the charging point (3.2 m)')
    assert run(rig, pad, 2, 'dock_start')['msg'].startswith('docking started: going')
    docking.answers['cancel'] = (False, 'busy (PROGRAM): dock_stop stops the charging program')
    busy = 'busy (PROGRAM): dock_stop stops the charging program'
    assert run(rig, pad, 3, 'dock_cancel') == refused(3, busy)
    assert run(rig, pad, 4, 'dock_stop') == {'ok': True, 'id': 4, 'msg': 'undock ok'}
    assert docking.calls == ['dock', 'dock', 'cancel', 'undock']


def test_mark_dock_stores_the_map_pose_of_a_localized_robot(rig, tmp_path):
    FakeMux(rig)
    FakeDocking(rig)
    point = FakeChargingPoint(rig)
    routes = FakeRoutes(rig, tmp_path)
    pad, _ = rig.connect()
    not_localized = 'not localized: the charging point is a map pose'
    assert run(rig, pad, 1, 'mark_dock') == refused(1, not_localized)
    rig.localization.publish(LocalizationStatus(state=LocalizationStatus.LOCALIZED, source='tag'))
    rig.state(pad, where=lambda s: s['localization'] != 'none' and 'pose' in s)
    assert run(rig, pad, 2, 'mark_dock') == {
        'ok': True, 'id': 2, 'msg': 'charging point set',
        'data': {'x': 1.5, 'y': -0.25, 'yaw': 0.5}}  # fmt: skip
    assert [tuple(round(v, 6) for v in r) for r in point.requests] == [(1.5, -0.25, 0.5)]
    point.answer = (False, 'cannot write charging_point.json: disk full')
    assert run(rig, pad, 3, 'mark_dock') == refused(3, point.answer[1])
    point.publishing = False  # no fresh pose: refused before any call
    time.sleep(1.3)
    result = run(rig, pad, 4, 'mark_dock')
    assert not result['ok'] and result['msg'].startswith('no robot pose in the map: ')
    routes.site('')
    assert wait_for(lambda: rig.node._commands.routes.site == '', 2.0)
    assert run(rig, pad, 5, 'mark_dock')['msg'] == 'no active site: load a site first'
    assert len(point.requests) == 2


ON_THE_DOCK = 'dock_stop first, then mark the point in front of the dock'


@pytest.mark.parametrize(
    ('state', 'charging', 'charge_state', 'refusal'),
    [
        (S.DOCKED, True, 'charging', f'the robot is docked: {ON_THE_DOCK}'),
        (S.PROGRAM, False, 'docking', f"the robot's charging program runs: {ON_THE_DOCK}"),
        (S.UNDOCKING, False, 'undocking',
         'the robot leaves the dock: wait for idle, then mark the point in front of the dock'),
        (S.FAILED, False, 'error', f'the robot reports charge_state error: {ON_THE_DOCK}'),
    ],
    ids=['docked', 'program', 'undocking', 'charge_state_error'],
)  # fmt: skip
def test_mark_dock_is_refused_while_the_robot_is_on_or_at_the_dock(
    rig, tmp_path, state, charging, charge_state, refusal
):
    """The charging point is the pose in front of the dock, not the dock itself."""
    # marked on the dock, dock_start would drive the robot onto it with Dharma's navigation
    FakeMux(rig)
    docking = FakeDocking(rig, hz=10.0)
    point = FakeChargingPoint(rig)
    FakeRoutes(rig, tmp_path)
    pad, _ = rig.connect()
    rig.localization.publish(LocalizationStatus(state=LocalizationStatus.LOCALIZED, source='tag'))
    docking.set(state, 'on the dock', charging=charging, charge_state=charge_state)
    rig.state(pad, where=lambda s: s['localization'] != 'none' and 'pose' in s
              and s.get('docking', {}).get('message') == 'on the dock')  # fmt: skip
    assert run(rig, pad, 1, 'mark_dock') == refused(1, refusal)
    assert point.requests == []
    docking.set(S.IDLE, 'undocked', charge_state='idle')  # in front of the dock again
    rig.state(pad, where=lambda s: s.get('docking', {}).get('message') == 'undocked')
    assert run(rig, pad, 2, 'mark_dock')['msg'] == 'charging point set'
    assert len(point.requests) == 1


def test_mark_dock_is_refused_while_the_bridges_charge_state_names_a_task(ros, request, tmp_path):
    """With drive.charge_state_topic, the driver's word refuses even if docking_node has none."""
    name = f'k{abs(hash(request.node.name)) % 10**8}'
    params = [
        Parameter('robot.driver.namespace', value=f'{name}_dog'),
        Parameter('drive.charge_state_topic', value='charge_state'),
    ]
    rig = Rig(name, tmp_path, params)
    try:
        with rig.paused():
            pub = rig.helper.create_publisher(String, f'/{name}_dog/charge_state', LATCHED)
        FakeMux(rig)
        FakeDocking(rig)  # IDLE, no charge_state: docking_node reads no driver topic
        point = FakeChargingPoint(rig)
        FakeRoutes(rig, tmp_path)
        pad, _ = rig.connect()
        rig.localization.publish(
            LocalizationStatus(state=LocalizationStatus.LOCALIZED, source='tag')
        )
        pub.publish(String(data='charging'))
        rig.state(pad, where=lambda s: s.get('charge') == 'charging' and 'pose' in s
                  and s['localization'] != 'none')  # fmt: skip
        refusal = f'the robot reports charge_state charging: {ON_THE_DOCK}'
        assert run(rig, pad, 1, 'mark_dock') == refused(1, refusal)
        assert point.requests == []
        pub.publish(String(data='idle'))
        rig.state(pad, where=lambda s: s.get('charge') == 'idle')
        assert run(rig, pad, 2, 'mark_dock')['msg'] == 'charging point set'
        assert len(point.requests) == 1
    finally:
        rig.close()
