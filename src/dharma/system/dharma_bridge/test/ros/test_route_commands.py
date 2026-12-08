"""Route commands: record, mark, list, info, load, get, delete, and the route stream."""

from __future__ import annotations

import pytest
from rig import LAST_ROUTE, FakeMux, FakeRoutes

from dharma_bridge.core.elements import decode_json, join_segments, parse_segment
from dharma_bridge.core.types import Cause, TypeId
from dharma_utils.testing import wait_for

NAMES = ('record_start', 'record_stop', 'mark_stop', 'list_routes', 'route_info')
NAMES += ('load_route', 'get_route', 'delete_route')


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


@pytest.mark.parametrize('name', ['route_info', 'load_route', 'delete_route'])
def test_paths_are_refused(rig, stack, name):
    pad, _ = rig.connect()
    result = run(rig, pad, 8, name, {'file': '../../etc/passwd'})
    assert not result['ok'] and result['msg'].startswith('file must be a route name')
    assert stack.calls == []


def test_load_route_inside_the_site(rig, stack):
    pad, _ = rig.connect()
    result = run(rig, pad, 9, 'load_route', {'file': 'a.csv'})
    assert result['ok'] and stack.calls == [('load', 'yard/routes/a.csv')]


@pytest.mark.parametrize('name', ['list_routes', 'load_route', 'delete_route'])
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


def test_delete_route_moves_it_to_deleted(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)], mtime=1000.0)
    stack.write('b.csv', [(0, 0, 0), (2, 0, 0)], mtime=2000.0)
    kept = (stack.routes / 'a.csv').read_text()
    pad, _ = rig.connect()
    assert run(rig, pad, 13, 'delete_route', {'file': 'a.csv'}) == {
        'ok': True,
        'id': 13,
        'msg': 'deleted a.csv',
        'data': {'file': 'a.csv'},
    }
    assert not (stack.routes / 'a.csv').exists()
    assert (stack.routes / '.deleted' / 'a.csv').read_text() == kept
    result = run(rig, pad, 14, 'list_routes')
    assert result['msg'] == '1 routes in yard'
    assert result['data'] == [{'file': 'b.csv', 'created': 2000.0}]


def test_delete_route_keeps_a_deleted_route_of_the_same_name(rig, stack):
    pad, _ = rig.connect()
    for cid, x in ((15, 1), (16, 2)):
        stack.write('a.csv', [(0, 0, 0), (x, 0, 0)])
        assert run(rig, pad, cid, 'delete_route', {'file': 'a.csv'})['msg'] == 'deleted a.csv'
    last = {p.name: p.read_text().splitlines()[-1] for p in (stack.routes / '.deleted').iterdir()}
    assert last == {'a.csv': '1,0,0,0', 'a-1.csv': '2,0,0,0'}


@pytest.mark.parametrize(
    'file', ['../../etc/passwd', 'a/b.csv', '.a.csv', '.deleted', 'A.csv', 'a\n.csv', None]
)
def test_delete_route_takes_a_route_name_only(rig, stack, file):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    result = run(rig, pad, 17, 'delete_route', {'file': file})
    assert not result['ok'] and result['msg'].startswith('file must be a route name')
    assert sorted(p.name for p in stack.routes.iterdir()) == ['a.csv']


def test_delete_route_of_an_unknown_file(rig, stack):
    pad, _ = rig.connect()
    assert run(rig, pad, 18, 'delete_route', {'file': 'none.csv'}) == {
        'ok': False,
        'id': 18,
        'msg': 'no route none.csv in yard',
    }
    assert not (stack.routes / '.deleted').exists()


def test_delete_route_refuses_the_route_being_recorded(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert run(rig, pad, 19, 'record_start')['ok']
    stack.write('x.csv', [(0, 0, 0)])  # the recorder's first flush
    assert run(rig, pad, 20, 'delete_route', {'file': 'x.csv'}) == {
        'ok': False,
        'id': 20,
        'msg': 'x.csv is being recorded: stop the recording first',
    }
    assert run(rig, pad, 21, 'delete_route', {'file': 'a.csv'})['ok']
    assert run(rig, pad, 22, 'record_stop')['ok']
    assert run(rig, pad, 23, 'delete_route', {'file': 'x.csv'})['ok']


def test_delete_route_refuses_all_while_the_recording_names_no_file(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert run(rig, pad, 24, 'record_start')['ok']
    rig.node._commands.routes.recorded = None  # a recorder answer without 'recording <path>'
    refused = run(rig, pad, 25, 'delete_route', {'file': 'a.csv'})
    assert refused['msg'] == 'a route is being recorded: stop the recording first'
    assert (stack.routes / 'a.csv').exists()


def test_delete_route_refuses_the_loaded_route(rig, stack):
    for name in ('a.csv', 'b.csv', 'c.csv'):
        stack.write(name, [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert run(rig, pad, 26, 'load_route', {'file': 'a.csv'})['ok']
    assert run(rig, pad, 27, 'delete_route', {'file': 'a.csv'}) == {
        'ok': False,
        'id': 27,
        'msg': 'a.csv is the loaded route: load another route first',
    }
    stack.load_elsewhere('b.csv')  # another client loads b: the path loader names it
    refused = run(rig, pad, 28, 'delete_route', {'file': 'b.csv'})
    assert refused['msg'] == 'b.csv is the loaded route: load another route first'
    assert run(rig, pad, 29, 'delete_route', {'file': 'a.csv'})['ok']
    assert run(rig, pad, 30, 'delete_route', {'file': 'c.csv'})['ok']
    assert (stack.routes / 'b.csv').exists()


def test_delete_route_compares_whole_paths_with_the_loaded_route(rig, stack, tmp_path):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    other = tmp_path / 'sites' / 'lab' / 'routes' / 'a.csv'  # loaded: a.csv of another site
    (tmp_path / LAST_ROUTE).write_text(f'{other}\n')
    pad, _ = rig.connect()
    assert run(rig, pad, 31, 'delete_route', {'file': 'a.csv'})['ok']


def test_delete_route_without_the_remember_file_keeps_its_own_load(rig, tmp_path):
    FakeMux(rig)
    stack = FakeRoutes(rig, tmp_path, remember=False)
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert run(rig, pad, 32, 'load_route', {'file': 'a.csv'})['ok']
    refused = run(rig, pad, 33, 'delete_route', {'file': 'a.csv'})
    assert refused['msg'] == 'a.csv is the loaded route: load another route first'
    assert (stack.routes / 'a.csv').exists()
