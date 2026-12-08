"""rename_route: a route of the active site gets a new name, never one another file holds."""

from __future__ import annotations

import os

import pytest
from rig import FakeMux, FakeRoutes

from dharma_bridge.core.elements import decode_json

NAME_RULE = 'to must be a route name: 1-48 of a-z, 0-9, _ and -, first a-z or 0-9'
RECORDED = 'x.csv is being recorded: stop the recording first'
MISSING = object()  # args without this key
BAD_FILES = ('../../etc/passwd', 'a/b.csv', 'a', 'A.csv', '.csv', 'a\n.csv', None, MISSING)
BAD_NAMES = (MISSING, None, 3, '', '.csv', 'Gate', 'gate loop', '../b', 'b/c', 'b.txt')
BAD_NAMES += ('b.csv.csv', '-b', 'b' * 49, 'b\n')


@pytest.fixture
def stack(rig, tmp_path):
    FakeMux(rig)
    return FakeRoutes(rig, tmp_path)


def run(rig, pad, cid: int, name: str, args=None) -> dict:
    rig.send(pad.command(cid, name, args))
    done = rig.result(pad, cid)
    return {'ok': not done.negative, **decode_json(done.element)}


def rename(rig, pad, cid: int, file, to) -> dict:
    args = {key: value for key, value in (('file', file), ('to', to)) if value is not MISSING}
    return run(rig, pad, cid, 'rename_route', args)


def refused(cid: int, msg: str) -> dict:
    return {'ok': False, 'id': cid, 'msg': msg}


def names(stack) -> list:
    return sorted(p.name for p in stack.routes.iterdir())


def test_offered(rig):
    _, welcome = rig.connect()
    assert 'rename_route' in welcome['commands']


def test_rename_route_then_list_routes(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)], mtime=1000.0)
    stack.write('b.csv', [(0, 0, 0), (2, 0, 0)], mtime=2000.0)
    text = (stack.routes / 'a.csv').read_text()
    pad, _ = rig.connect()
    assert rename(rig, pad, 1, 'a.csv', 'gate-loop') == {
        'ok': True,
        'id': 1,
        'msg': 'renamed a.csv to gate-loop.csv',
        'data': {'file': 'gate-loop.csv'},
    }
    assert names(stack) == ['b.csv', 'gate-loop.csv']
    assert (stack.routes / 'gate-loop.csv').read_text() == text
    result = run(rig, pad, 2, 'list_routes')
    assert result['msg'] == '2 routes in yard'
    assert result['data'] == [
        {'file': 'b.csv', 'created': 2000.0},
        {'file': 'gate-loop.csv', 'created': 1000.0},  # a rename: the recording time stays
    ]


def test_a_trailing_csv_is_taken(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    result = rename(rig, pad, 3, 'a.csv', 'gate_2.csv')
    assert result['msg'] == 'renamed a.csv to gate_2.csv'
    assert result['data'] == {'file': 'gate_2.csv'}
    assert names(stack) == ['gate_2.csv']


@pytest.mark.parametrize('file', BAD_FILES)
def test_file_must_be_a_route_name(rig, stack, file):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    result = rename(rig, pad, 4, file, 'b')
    assert not result['ok'] and result['msg'].startswith('file must be a route name')
    assert names(stack) == ['a.csv']


@pytest.mark.parametrize('to', BAD_NAMES)
def test_to_must_be_a_route_name(rig, stack, to):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert rename(rig, pad, 5, 'a.csv', to) == refused(5, NAME_RULE)
    assert names(stack) == ['a.csv']


def test_the_same_name(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    for cid, to in ((6, 'a'), (7, 'a.csv')):
        assert rename(rig, pad, cid, 'a.csv', to) == refused(cid, 'a.csv already has that name')
    assert names(stack) == ['a.csv']


def test_without_a_site(rig, tmp_path):
    FakeMux(rig)
    FakeRoutes(rig, tmp_path, site='')
    pad, _ = rig.connect()
    assert rename(rig, pad, 8, 'a.csv', 'b') == refused(8, 'no active site: load a site first')


def test_an_unknown_file(rig, stack):
    stack.write('b.csv', [(0, 0, 0), (1, 0, 0)])
    (stack.routes / 'd.csv').mkdir()  # a directory is no route
    pad, _ = rig.connect()
    for cid, file in ((9, 'none.csv'), (10, 'd.csv')):
        assert rename(rig, pad, cid, file, 'b') == refused(cid, f'no route {file} in yard')
    assert names(stack) == ['b.csv', 'd.csv']


def test_never_over_another_file(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    stack.write('b.csv', [(0, 0, 0), (2, 0, 0)])
    (stack.routes / 'c.csv').mkdir()
    os.symlink(stack.routes / 'none', stack.routes / 'd.csv')  # a dangling link holds its name
    texts = {name: (stack.routes / name).read_text() for name in ('a.csv', 'b.csv')}
    pad, _ = rig.connect()
    for cid, to in ((11, 'b'), (12, 'c.csv'), (13, 'd')):
        assert rename(rig, pad, cid, 'a.csv', to) == refused(cid, f'{to[0]}.csv already exists')
    assert {name: (stack.routes / name).read_text() for name in texts} == texts


def test_a_name_taken_meanwhile_is_never_replaced(rig, stack, monkeypatch):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    link = os.link

    def late(source, target, **kwargs):  # b.csv appears after every check of the bridge
        stack.write('b.csv', [(0, 0, 0), (9, 0, 0)])
        return link(source, target, **kwargs)

    monkeypatch.setattr(os, 'link', late)
    pad, _ = rig.connect()
    assert rename(rig, pad, 14, 'a.csv', 'b') == refused(14, 'b.csv already exists')
    assert (stack.routes / 'b.csv').read_text().endswith('\n9,0,0,0\n')
    assert names(stack) == ['a.csv', 'b.csv']


def test_the_route_being_recorded_keeps_its_name(rig, stack):
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert run(rig, pad, 15, 'record_start')['ok']  # the recorder names <routes>/x.csv
    assert rename(rig, pad, 16, 'a.csv', 'x') == refused(16, RECORDED)  # before its first write
    stack.write('x.csv', [(0, 0, 0)])  # the recorder's first flush
    assert rename(rig, pad, 17, 'x.csv', 'gate') == refused(17, RECORDED)
    assert rename(rig, pad, 18, 'a.csv', 'b')['ok']  # another route, while recording
    assert run(rig, pad, 19, 'record_stop')['ok']
    assert rename(rig, pad, 20, 'x.csv', 'gate')['ok']
    assert names(stack) == ['b.csv', 'gate.csv']


def test_the_loaded_route_keeps_its_name(rig, stack):
    for name in ('a.csv', 'b.csv', 'c.csv'):
        stack.write(name, [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert run(rig, pad, 21, 'load_route', {'file': 'a.csv'})['ok']
    loaded = 'a.csv is the loaded route: load another route first'
    assert rename(rig, pad, 22, 'a.csv', 'd') == refused(22, loaded)
    assert rename(rig, pad, 23, 'b.csv', 'a') == refused(23, 'a.csv already exists')
    stack.load_elsewhere('b.csv')  # another client loads b: the path loader names it
    loaded = 'b.csv is the loaded route: load another route first'
    assert rename(rig, pad, 24, 'b.csv', 'd') == refused(24, loaded)
    (stack.routes / 'b.csv').unlink()  # gone by hand: the path loader still starts with b.csv
    assert rename(rig, pad, 25, 'c.csv', 'b') == refused(25, loaded)
    assert rename(rig, pad, 26, 'a.csv', 'd')['ok']
    assert names(stack) == ['c.csv', 'd.csv']


def test_without_the_remember_file_its_own_load_is_kept(rig, tmp_path):
    FakeMux(rig)
    stack = FakeRoutes(rig, tmp_path, remember=False)
    stack.write('a.csv', [(0, 0, 0), (1, 0, 0)])
    pad, _ = rig.connect()
    assert run(rig, pad, 26, 'load_route', {'file': 'a.csv'})['ok']
    loaded = 'a.csv is the loaded route: load another route first'
    assert rename(rig, pad, 27, 'a.csv', 'b') == refused(27, loaded)
    assert names(stack) == ['a.csv']
