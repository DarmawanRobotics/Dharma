"""Routes of the active site on disk: names, the list, points, deleting one, loads running."""

from __future__ import annotations

import os

import pytest

from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.routes import (
    DELETED,
    LoadCalls,
    RouteError,
    RouteTooLargeError,
    delete_route,
    deleted_name,
    file_refusal,
    list_routes,
    recorded_file,
    remembered_route,
    route_info,
    route_rows,
    site_path,
)
from dharma_bridge.core.types import MAX_JSON

HEADER = 'x,y,yaw_deg,dwell_sec\n'


def write(directory, name: str, rows, mtime: float = 0.0) -> str:
    os.makedirs(directory, exist_ok=True)
    full = os.path.join(directory, name)
    with open(full, 'w', encoding='utf-8') as f:
        f.write(HEADER + ''.join(f'{x},{y},0.0,{d}\n' for x, y, d in rows))
    if mtime:
        os.utime(full, (mtime, mtime))
    return full


@pytest.mark.parametrize('name', ['20261015_093012.csv', 'gate-loop.csv', 'a.csv'])
def test_valid_files(name):
    assert file_refusal(name) is None


@pytest.mark.parametrize(
    'name', ['', '../x.csv', 'a/b.csv', 'x.txt', 'X.csv', '.csv', None, 3, 'a.csv/', 'a\n.csv']
)
def test_invalid_files(name):
    assert file_refusal(name) == 'file must be a route name like 20261015_093012.csv'


def test_site_path():
    assert site_path('yard', 'a.csv') == 'yard/routes/a.csv'


def test_list_newest_first(tmp_path):
    write(tmp_path, 'old.csv', [(0, 0, 0)], mtime=1000.0)
    write(tmp_path, 'new.csv', [(0, 0, 0)], mtime=2000.0)
    write(tmp_path, 'notes.txt', [], mtime=3000.0)
    write(tmp_path, 'Bad Name.csv', [], mtime=3000.0)
    write(tmp_path, 'bad\n.csv', [], mtime=3000.0)
    assert list_routes(str(tmp_path)) == [
        {'file': 'new.csv', 'created': 2000.0},
        {'file': 'old.csv', 'created': 1000.0},
    ]


def test_list_of_a_missing_directory(tmp_path):
    assert list_routes(str(tmp_path / 'none')) == []


def test_list_fits_one_answer(tmp_path):
    for n in range(400):
        write(tmp_path, f'route-{n:03d}-with-a-long-name.csv', [(0, 0, 0)], mtime=1000.0 + n)
    listed = list_routes(str(tmp_path))
    assert 0 < len(listed) < 400 and listed[0]['file'] == 'route-399-with-a-long-name.csv'
    assert len(encode_json({'id': 1, 'msg': 'x' * 100, 'data': listed})) <= MAX_JSON


def test_route_info(tmp_path):
    write(tmp_path, 'a.csv', [(0, 0, 0), (1.23456, 2, 10), (3, 4, 0)], mtime=1500.0)
    assert route_info(str(tmp_path), 'a.csv') == {
        'file': 'a.csv',
        'points': [[0.0, 0.0, 0.0], [1.235, 2.0, 10.0], [3.0, 4.0, 0.0]],
        'created': 1500.0,
    }


def test_route_info_fits_one_answer_with_every_stop(tmp_path):
    rows = [(i * 0.1 + 0.123, -i * 0.1 - 0.456, 5.0 if i % 500 == 7 else 0.0) for i in range(5000)]
    write(tmp_path, 'long.csv', rows)
    info = route_info(str(tmp_path), 'long.csv')
    assert len(encode_json({'id': 1, 'msg': 'x' * 100, 'data': info})) <= MAX_JSON
    assert sum(1 for p in info['points'] if p[2] > 0) == 10
    assert info['points'][0][0] == 0.123 and info['points'][-1][0] == round(4999 * 0.1 + 0.123, 3)


def test_route_info_too_large_with_its_stops(tmp_path):
    rows = [(i * 0.1 + 0.123, -i * 0.1 - 0.456, 5.0) for i in range(5000)]
    write(tmp_path, 'stops.csv', rows)
    with pytest.raises(RouteTooLargeError):
        route_info(str(tmp_path), 'stops.csv')


def test_route_info_errors(tmp_path):
    with pytest.raises(RouteError):
        route_info(str(tmp_path), 'none.csv')
    (tmp_path / 'bad.csv').write_text(HEADER + 'a,b,c,d\n')
    with pytest.raises(RouteError):
        route_info(str(tmp_path), 'bad.csv')


def test_route_rows_keeps_stops():
    points = [(float(i), 0.0, 3.0 if i == 50 else 0.0) for i in range(100)]
    rows = route_rows(points, 10)
    assert [50.0, 0.0, 3.0] in rows and rows[0][0] == 0.0 and rows[-1][0] == 99.0


def test_delete_moves_the_route_into_deleted(tmp_path):
    full = write(tmp_path, 'a.csv', [(0, 0, 0), (1, 0, 0)], mtime=1500.0)
    text = (tmp_path / 'a.csv').read_text()
    assert delete_route(str(tmp_path), 'a.csv') == 'a.csv'
    kept = tmp_path / DELETED / 'a.csv'
    assert not os.path.exists(full) and kept.read_text() == text
    assert os.path.getmtime(kept) == 1500.0  # a rename: the recording time stays


def test_delete_adds_a_suffix_for_a_name_deleted_before(tmp_path):
    names = []
    for x in range(3):
        write(tmp_path, 'a.csv', [(x, 0, 0)])
        names.append(delete_route(str(tmp_path), 'a.csv'))
    assert names == ['a.csv', 'a-1.csv', 'a-2.csv']
    for x, name in enumerate(names):
        assert (tmp_path / DELETED / name).read_text().endswith(f'\n{x},0,0.0,0\n')


def test_deleted_name_skips_whatever_holds_the_name(tmp_path):
    (tmp_path / 'a.csv').write_text('')
    (tmp_path / 'a-1.csv').mkdir()
    os.symlink(tmp_path / 'none', tmp_path / 'a-2.csv')  # a dangling link holds its name too
    assert deleted_name(str(tmp_path), 'a.csv') == 'a-3.csv'
    assert deleted_name(str(tmp_path), 'b.csv') == 'b.csv'


def test_delete_of_a_missing_route(tmp_path):
    (tmp_path / 'd.csv').mkdir()  # a directory is no route
    for name in ('none.csv', 'd.csv'):
        with pytest.raises(FileNotFoundError):
            delete_route(str(tmp_path), name)
    assert not (tmp_path / DELETED).exists()


@pytest.mark.parametrize(
    'name', ['../outside.csv', 'a/../../outside.csv', '.deleted', 'a\n.csv', None]
)
def test_delete_takes_a_route_name_only(tmp_path, name):
    routes = tmp_path / 'routes'
    write(routes, 'a.csv', [(0, 0, 0)])
    write(routes, 'a\n.csv', [(0, 0, 0)])  # a file of that name is still no route
    write(tmp_path, 'outside.csv', [(0, 0, 0)])
    with pytest.raises(ValueError):
        delete_route(str(routes), name)
    assert (tmp_path / 'outside.csv').exists() and not (routes / DELETED).exists()


def test_a_failed_delete_leaves_the_route(tmp_path):
    write(tmp_path, 'a.csv', [(0, 0, 0)])
    (tmp_path / DELETED).write_text('')  # a file where the folder belongs
    with pytest.raises(OSError):
        delete_route(str(tmp_path), 'a.csv')
    assert (tmp_path / 'a.csv').exists()


def test_list_after_a_delete(tmp_path):
    write(tmp_path, 'a.csv', [(0, 0, 0)], mtime=1000.0)
    write(tmp_path, 'b.csv', [(0, 0, 0)], mtime=2000.0)
    delete_route(str(tmp_path), 'b.csv')
    write(tmp_path / DELETED, 'c.csv', [(0, 0, 0)], mtime=3000.0)
    assert list_routes(str(tmp_path)) == [{'file': 'a.csv', 'created': 1000.0}]


@pytest.mark.parametrize(
    ('message', 'file'),
    [
        ('recording /sites/lab/routes/2026-12-08_20-05-01.csv', '2026-12-08_20-05-01.csv'),
        ('recording yard/routes/x.csv', 'x.csv'),
        ('already recording /sites/lab/routes/a.csv', None),
        ('recording /sites/lab/routes/Bad Name.csv', None),
        ('recording ', None),
        ('', None),
        (None, None),
    ],
)
def test_recorded_file(message, file):
    assert recorded_file(message) == file


def test_remembered_route(tmp_path, monkeypatch):
    route = write(tmp_path / 'routes', 'a.csv', [(0, 0, 0)])
    os.symlink(tmp_path / 'routes', tmp_path / 'link')
    memory = tmp_path / '.dharma' / 'last_route'
    memory.parent.mkdir()
    memory.write_text(f'{tmp_path / "link" / "a.csv"}\n')  # what the path loader wrote
    monkeypatch.setenv('HOME', str(tmp_path))
    assert remembered_route('~/.dharma/last_route') == os.path.realpath(route)
    nuls = (b'\x00' * 8, b'/sites/yard/routes/a\x00.csv\n')  # zero-filled by a power cut, a path
    for text in (b'\n', b'\xff\xfe', *nuls):
        memory.write_bytes(text)
        assert remembered_route(str(memory)) is None
    assert remembered_route(str(tmp_path / 'none')) is None
    assert remembered_route('') is None


def test_remembered_route_with_a_nul_on_every_python(tmp_path, monkeypatch):
    memory = tmp_path / 'last_route'
    memory.write_bytes(b'/sites/yard/routes/a\x00.csv\n')
    monkeypatch.setattr(os.path, 'realpath', lambda path: path)  # Python 3.8: no ValueError
    assert remembered_route(str(memory)) is None


LOADING = 'a.csv is being loaded: wait for load_route'
UNANSWERED = 'a.csv may still be loading: load another route first'


def test_load_calls_refuse_a_route_while_a_call_loads_it():
    loads = LoadCalls()
    one, two = loads.begin('/r/a.csv'), loads.begin('/r/a.csv')
    assert loads.refusal('/r/a.csv', 'a.csv') == LOADING
    assert loads.refusal('/r/b.csv', 'b.csv') is None
    loads.end(one, ok=False, answered=True)  # refused by the path loader: two still runs
    assert loads.refusal('/r/a.csv', 'a.csv') == LOADING
    loads.end(two, ok=True, answered=True)  # loaded: the remember file names it from now on
    assert loads.refusal('/r/a.csv', 'a.csv') is None


def test_load_calls_keep_an_unanswered_call_until_a_later_call_loads():
    loads = LoadCalls()
    call = loads.begin('/r/a.csv')
    loads.end(call, ok=False, answered=False)  # timed out: the path loader may go on with it
    assert loads.refusal('/r/a.csv', 'a.csv') == UNANSWERED
    failed, loaded = loads.begin('/r/b.csv'), loads.begin('/r/c.csv')
    loads.end(failed, ok=False, answered=True)  # a failed load leaves the route unknown
    assert loads.refusal('/r/a.csv', 'a.csv') == UNANSWERED
    loads.end(loaded, ok=True, answered=True)  # answered in turn: the path loader is past a
    assert loads.refusal('/r/a.csv', 'a.csv') is None


def test_load_calls_a_load_ends_no_unanswered_call_sent_after_it():
    loads = LoadCalls()
    first, second = loads.begin('/r/b.csv'), loads.begin('/r/a.csv')
    loads.end(second, ok=False, answered=False)
    loads.end(first, ok=True, answered=True)
    assert loads.refusal('/r/a.csv', 'a.csv') == UNANSWERED


def test_load_calls_forget_a_call_that_never_went_out():
    loads = LoadCalls()
    call = loads.begin('/r/a.csv')
    loads.forget(call)
    loads.end(call, ok=False, answered=False)  # its chain still ends, without an answer
    assert loads.refusal('/r/a.csv', 'a.csv') is None


def test_load_calls_abandoned_with_the_session_stay_unanswered():
    loads = LoadCalls()
    loads.begin('/r/a.csv')
    loads.abandon()  # the session ended: its chains, and their answers, are dropped
    assert loads.refusal('/r/a.csv', 'a.csv') == UNANSWERED
