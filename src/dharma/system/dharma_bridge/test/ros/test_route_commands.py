"""Route commands: record, mark, list, info, load, get, and the route stream."""

from __future__ import annotations

import pytest
from rig import FakeMux, FakeRoutes

from dharma_bridge.core.elements import decode_json, join_segments, parse_segment
from dharma_bridge.core.types import Cause, TypeId
from dharma_utils.testing import wait_for

NAMES = ('record_start', 'record_stop', 'mark_stop', 'list_routes', 'route_info')
NAMES += ('load_route', 'get_route')


@pytest.fixture
def stack(rig, tmp_path):
    FakeMux(rig)
    return FakeRoutes(rig, tmp_path)


def run(rig, pad, cid: int, name: str, args=None) -> dict:
    rig.send(pad.command(cid, name, args))
    done = rig.result(pad, cid)
    return {'ok': not done.negative, **decode_json(done.element)}


def route(rig, pad, cause: int, timeout: float = 2.0) -> list:
    """Return the points of the next route stream with this cause."""
    asdu = rig.expect(pad, TypeId.M_RP_NA_1, timeout, lambda a: a.code == cause)
    payload = join_segments([parse_segment(asdu.element)])
    return decode_json(payload)['points']


def test_offered(rig):
    _, welcome = rig.connect()
    for name in NAMES:
        assert name in welcome['commands']


def test_recording(rig, stack):
    pad, _ = rig.connect()
    assert run(rig, pad, 1, 'record_start')['ok']
    assert rig.state(pad, where=lambda s: s['recording'])['recording']
    assert run(rig, pad, 2, 'mark_stop', {'dwell': 12.5}) == {
        'ok': True,
        'id': 2,
        'msg': 'stop point 1',
    }
    assert run(rig, pad, 3, 'record_stop')['ok']
    rig.state(pad, where=lambda s: not s['recording'])
    assert stack.calls == [('start',), ('mark', 12.5), ('stop',)]


def test_failed_stop_also_ends_recording(rig, stack):
    pad, _ = rig.connect()
    assert run(rig, pad, 1, 'record_start')['ok']
    stack.recording = False  # the recorder restarted
    assert not run(rig, pad, 2, 'record_stop')['ok']
    rig.state(pad, where=lambda s: not s['recording'])


@pytest.mark.parametrize('dwell', [0, -1, 'long', None, float('inf')])
def test_mark_stop_needs_a_dwell(rig, stack, dwell):
    pad, _ = rig.connect()
    result = run(rig, pad, 4, 'mark_stop', {'dwell': dwell} if dwell is not None else {})
    assert result == {'ok': False, 'id': 4, 'msg': 'dwell must be seconds above 0'}
    assert stack.calls == []


def test_list_routes_newest_first(rig, stack):
    stack.write('old.csv', [(0, 0, 0), (1, 0, 0)], mtime=1000.0)
    stack.write('new.csv', [(0, 0, 0), (1, 0, 0)], mtime=2000.0)
    pad, _ = rig.connect()
    result = run(rig, pad, 5, 'list_routes')
    assert result['ok'] and result['msg'] == '2 routes in yard'
    assert result['data'] == [
        {'file': 'new.csv', 'created': 2000.0},
        {'file': 'old.csv', 'created': 1000.0},
    ]


def test_route_info(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 2, 10), (3, 4, 0)], mtime=1500.0)
    pad, _ = rig.connect()
    result = run(rig, pad, 6, 'route_info', {'file': 'a.csv'})
    assert result['ok'] and result['data'] == {
        'file': 'a.csv',
        'points': [[0.0, 0.0, 0.0], [1.0, 2.0, 10.0], [3.0, 4.0, 0.0]],
        'created': 1500.0,
    }
    assert run(rig, pad, 7, 'route_info', {'file': 'none.csv'}) == {
        'ok': False,
        'id': 7,
        'msg': 'none.csv cannot be read',
    }


def test_route_info_too_large(rig, stack):
    stack.write('b.csv', [(i * 0.1 + 0.123, -i * 0.1 - 0.456, 5) for i in range(5000)])
    pad, _ = rig.connect()
    assert run(rig, pad, 8, 'route_info', {'file': 'b.csv'}) == {
        'ok': False,
        'id': 8,
        'msg': 'route too large for one answer',
    }


@pytest.mark.parametrize('name', ['route_info', 'load_route'])
def test_paths_are_refused(rig, stack, name):
    pad, _ = rig.connect()
    result = run(rig, pad, 8, name, {'file': '../../etc/passwd'})
    assert not result['ok'] and result['msg'].startswith('file must be a route name')
    assert stack.calls == []


def test_load_route_inside_the_site(rig, stack):
    pad, _ = rig.connect()
    result = run(rig, pad, 9, 'load_route', {'file': 'a.csv'})
    assert result['ok'] and stack.calls == [('load', 'yard/routes/a.csv')]


@pytest.mark.parametrize('name', ['list_routes', 'load_route'])
def test_without_a_site(rig, tmp_path, name):
    FakeMux(rig)
    FakeRoutes(rig, tmp_path, site='')
    pad, _ = rig.connect()
    result = run(rig, pad, 10, name, {'file': 'a.csv'})
    assert result == {'ok': False, 'id': 10, 'msg': 'no active site: load a site first'}


def test_route_at_session_start_then_on_change(rig, stack):
    stack.waypoints([(0, 0, 0), (1, 0, 5), (2, 0, 0)])
    assert wait_for(lambda: rig.node._commands.routes.points is not None, 2.0)
    pad = rig.handheld()
    rig.send(pad.startdt())
    assert pad.accept(rig.receive(until=bool)[0])
    rig.send(pad.session_open('secret', 'pad'))
    assert route(rig, pad, Cause.REQUEST) == [[0.0, 0.0, 0.0], [1.0, 0.0, 5.0], [2.0, 0.0, 0.0]]
    stack.waypoints([(0, 0, 0), (4, 0, 0)])
    assert route(rig, pad, Cause.SPONTANEOUS) == [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0]]


def test_get_route(rig, stack):
    pad, _ = rig.connect()
    assert run(rig, pad, 11, 'get_route') == {'ok': False, 'id': 11, 'msg': 'no route loaded'}
    stack.waypoints([(0, 0, 0), (1, 1, 0)])
    route(rig, pad, Cause.SPONTANEOUS)
    rig.send(pad.command(12, 'get_route'))
    assert route(rig, pad, Cause.REQUEST) == [[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]]
