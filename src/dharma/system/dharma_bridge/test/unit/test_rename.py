"""rename_route without ROS spinning: new names, the rename that never replaces, its refusals."""

from __future__ import annotations

import ctypes
import errno
import os
from types import SimpleNamespace

import pytest
from std_srvs.srv import Trigger

from dharma_bridge.core.commands import Command
from dharma_bridge.core.lock import Lock
from dharma_bridge.core.routes import NAME_RULE, list_routes, rename_route, route_file
from dharma_bridge.utils.routes import Routes

HEADER = 'x,y,yaw_deg,dwell_sec\n'
RENAMEAT2 = hasattr(ctypes.CDLL(None), 'renameat2')  # glibc 2.28 and later
LOADED = 'a.csv is the loaded route: load another route first'
LOADING = 'a.csv is being loaded: wait for load_route'
UNANSWERED = 'a.csv may still be loading: load another route first'
RECORDING = 'a route is being recorded: stop the recording first'
NO_NAMES = (None, 3, '', '.csv', 'Gate', 'a b', ' a', '../a', 'a/b', 'a.txt', 'a.csv.csv', '-a')
NO_NAMES += ('_a', 'a' * 49, 'a\n', 'a\n.csv', '.deleted')
NOT_ROUTES = (('../a.csv', 'b.csv'), ('a.csv', 'b'), ('a.csv', '../b.csv'), ('a.csv', 'B.csv'))
NOT_ROUTES += (('a.csv', 'b\n.csv'), (None, 'b.csv'), ('a.csv', None))


def write(directory, name: str, x: float = 1.0, mtime: float = 0.0) -> str:
    os.makedirs(directory, exist_ok=True)
    full = os.path.join(directory, name)
    with open(full, 'w', encoding='utf-8') as f:
        f.write(f'{HEADER}0,0,0.0,0\n{x},0,0.0,0\n')
    if mtime:
        os.utime(full, (mtime, mtime))
    return full


def last_x(directory, name: str) -> str:
    with open(os.path.join(directory, name), encoding='utf-8') as f:
        return f.read().splitlines()[-1].split(',')[0]


@pytest.mark.parametrize(
    ('name', 'file'),
    [
        ('gate-loop', 'gate-loop.csv'),
        ('gate-loop.csv', 'gate-loop.csv'),
        ('2026-12-08_20-05-01', '2026-12-08_20-05-01.csv'),
        ('a' * 48, 'a' * 48 + '.csv'),
        ('a' * 48 + '.csv', 'a' * 48 + '.csv'),
    ],
)
def test_route_file(name, file):
    assert route_file(name) == file


@pytest.mark.parametrize('name', NO_NAMES)
def test_route_file_of_no_name(name):
    assert route_file(name) is None


def test_rename_keeps_the_route_and_its_time(tmp_path):
    write(tmp_path, 'a.csv', mtime=1500.0)
    text = (tmp_path / 'a.csv').read_text()
    rename_route(str(tmp_path), 'a.csv', 'gate.csv')
    assert os.listdir(tmp_path) == ['gate.csv'] and (tmp_path / 'gate.csv').read_text() == text
    assert os.path.getmtime(tmp_path / 'gate.csv') == 1500.0  # list_routes' created stays
    assert os.stat(tmp_path / 'gate.csv').st_nlink == 1  # one name, no link left behind


def test_list_after_a_rename(tmp_path):
    write(tmp_path, 'a.csv', mtime=1000.0)
    write(tmp_path, 'b.csv', mtime=2000.0)
    rename_route(str(tmp_path), 'b.csv', 'c.csv')
    assert list_routes(str(tmp_path)) == [
        {'file': 'c.csv', 'created': 2000.0},
        {'file': 'a.csv', 'created': 1000.0},
    ]


def test_rename_never_replaces(tmp_path):
    write(tmp_path, 'a.csv', x=1.0)
    write(tmp_path, 'b.csv', x=2.0)
    (tmp_path / 'c.csv').mkdir()
    os.symlink(tmp_path / 'none', tmp_path / 'd.csv')  # a dangling link holds its name too
    for new in ('b.csv', 'c.csv', 'd.csv'):
        with pytest.raises(FileExistsError):
            rename_route(str(tmp_path), 'a.csv', new)
    assert last_x(tmp_path, 'a.csv') == '1.0' and last_x(tmp_path, 'b.csv') == '2.0'
    assert os.stat(tmp_path / 'a.csv').st_nlink == 1


def take_name_first(monkeypatch, directory, name: str, error: int = 0):
    """os.link: another writer takes name between the bridge's checks and the rename itself."""
    link = os.link

    def late(source, target, **kwargs):
        write(directory, name, x=9.0)
        if error:  # no hard links here (FAT, protected_hardlinks): renameat2 takes over
            raise OSError(error, os.strerror(error))
        return link(source, target, **kwargs)

    monkeypatch.setattr(os, 'link', late)


def test_a_name_taken_meanwhile_is_never_replaced(tmp_path, monkeypatch):
    write(tmp_path, 'a.csv', x=1.0)
    take_name_first(monkeypatch, tmp_path, 'b.csv')
    with pytest.raises(FileExistsError):
        rename_route(str(tmp_path), 'a.csv', 'b.csv')
    assert last_x(tmp_path, 'b.csv') == '9.0' and last_x(tmp_path, 'a.csv') == '1.0'


@pytest.mark.skipif(not RENAMEAT2, reason='no renameat2 in this C library')
def test_without_hard_links_renameat2_renames_and_never_replaces(tmp_path, monkeypatch):
    write(tmp_path, 'a.csv', x=1.0, mtime=1500.0)
    take_name_first(monkeypatch, tmp_path, 'b.csv', errno.EPERM)
    with pytest.raises(FileExistsError):
        rename_route(str(tmp_path), 'a.csv', 'b.csv')
    assert last_x(tmp_path, 'b.csv') == '9.0' and last_x(tmp_path, 'a.csv') == '1.0'
    take_name_first(monkeypatch, tmp_path, 'b.csv', errno.EOPNOTSUPP)
    rename_route(str(tmp_path), 'a.csv', 'c.csv')
    assert sorted(os.listdir(tmp_path)) == ['b.csv', 'c.csv']
    assert last_x(tmp_path, 'c.csv') == '1.0' and os.path.getmtime(tmp_path / 'c.csv') == 1500.0


def test_without_hard_links_or_renameat2_nothing_moves(tmp_path, monkeypatch):
    write(tmp_path, 'a.csv')
    take_name_first(monkeypatch, tmp_path, 'x.csv', errno.EPERM)
    monkeypatch.setattr(ctypes, 'CDLL', lambda *args, **kwargs: SimpleNamespace())
    with pytest.raises(OSError) as raised:
        rename_route(str(tmp_path), 'a.csv', 'b.csv')
    assert raised.value.errno == errno.ENOSYS
    assert sorted(os.listdir(tmp_path)) == ['a.csv', 'x.csv']


def test_a_failed_unlink_leaves_one_name(tmp_path, monkeypatch):
    source = write(tmp_path, 'a.csv')
    unlink = os.unlink

    def refuse(path, *args, **kwargs):
        if os.fspath(path) == source:
            raise PermissionError(errno.EACCES, 'Permission denied')
        return unlink(path, *args, **kwargs)

    monkeypatch.setattr(os, 'unlink', refuse)
    with pytest.raises(PermissionError):
        rename_route(str(tmp_path), 'a.csv', 'b.csv')
    assert os.listdir(tmp_path) == ['a.csv'] and os.stat(source).st_nlink == 1


def test_a_route_removed_meanwhile_keeps_its_new_name(tmp_path, monkeypatch):
    source = write(tmp_path, 'a.csv', x=1.0)
    unlink = os.unlink

    def removed_first(path, *args, **kwargs):
        if os.fspath(path) == source:
            unlink(path)  # another writer removed the old name first
        return unlink(path, *args, **kwargs)

    monkeypatch.setattr(os, 'unlink', removed_first)
    rename_route(str(tmp_path), 'a.csv', 'b.csv')
    assert os.listdir(tmp_path) == ['b.csv'] and last_x(tmp_path, 'b.csv') == '1.0'


def test_rename_of_a_missing_route(tmp_path):
    (tmp_path / 'd.csv').mkdir()  # a directory is no route
    for name in ('none.csv', 'd.csv'):
        with pytest.raises(FileNotFoundError):
            rename_route(str(tmp_path), name, 'b.csv')
    assert os.listdir(tmp_path) == ['d.csv']


@pytest.mark.parametrize(('file', 'new'), NOT_ROUTES)
def test_rename_takes_route_names_only(tmp_path, file, new):
    routes = tmp_path / 'routes'
    write(routes, 'a.csv')
    write(tmp_path, 'a.csv')
    with pytest.raises(ValueError):
        rename_route(str(routes), file, new)
    assert os.listdir(routes) == ['a.csv'] and sorted(os.listdir(tmp_path)) == ['a.csv', 'routes']


ANSWER = SimpleNamespace()  # a response of the path loader: the call was answered


class Commands:
    def __init__(self):
        self.answers, self.chains = [], []
        self.sent = True  # False: the service was not available, no call went out

    def finish(self, cid, ok, msg, data=None):
        self.answers.append((cid, ok, msg, data))

    def chain(self, cid, steps, now, data=None, done=None, timeout=None):
        self.chains.append(done)
        return SimpleNamespace(sent=self.sent)


class Node:
    def __init__(self):
        self.log = SimpleNamespace(info=self.record, warning=self.record)
        self.records = []
        self.lock = Lock()  # the bridge's lock, which Routes shares

    def record(self, message, **fields):
        self.records.append((message, fields))

    def guarded(self, callback):
        return callback

    def create_subscription(self, *args):
        return None


@pytest.fixture
def bridge(tmp_path):
    """Routes of the active site yard with a node, commands and a config of fakes."""
    commands = SimpleNamespace(sites_dir=str(tmp_path), loaded_route_file=str(tmp_path / 'last'))
    config = SimpleNamespace(commands=commands, telemetry=SimpleNamespace(route_max_points=600))
    routes = Routes(Node(), Commands(), None, config)
    routes.site = 'yard'
    return routes


def rename(routes: Routes, cid: int, file: str, to: str, now: float = 0.0) -> tuple:
    routes.handlers()['rename_route'](Command(cid, 'rename_route', {'file': file, 'to': to}), now)
    return routes._commands.answers[-1]


def load(routes: Routes, cid: int, file: str):
    """Start load_route of file; return its done, which the end of the call runs."""
    routes.handlers()['load_route'](Command(cid, 'load_route', {'file': file}), 0.0)
    return routes._commands.chains[-1]


def test_a_recording_of_an_unknown_file_keeps_every_name(bridge, tmp_path):
    write(tmp_path / 'yard' / 'routes', 'a.csv')
    bridge.handlers()['record_start'](Command(1, 'record_start'), 0.0)
    bridge._commands.chains[-1](True, Trigger.Response(success=True, message='recording'))
    assert rename(bridge, 2, 'a.csv', 'b') == (2, False, RECORDING, None)
    bridge._on_saved(None)  # route/saved: the recording ended
    assert rename(bridge, 3, 'a.csv', 'b')[1:3] == (True, 'renamed a.csv to b.csv')


def test_a_rename_the_file_system_refuses(bridge, tmp_path, monkeypatch):
    routes = tmp_path / 'yard' / 'routes'
    write(routes, 'a.csv')

    def broken(source, target, **kwargs):
        raise OSError(errno.EIO, 'Input/output error', source)

    monkeypatch.setattr(os, 'link', broken)
    assert rename(bridge, 4, 'a.csv', 'b') == (4, False, 'a.csv could not be renamed', None)
    message, fields = bridge._node.records[-1]
    assert message == 'route not renamed' and fields['to'] == 'b.csv'
    assert os.listdir(routes) == ['a.csv']


def test_the_route_loaded_in_another_site_is_not_this_one(bridge, tmp_path):
    write(tmp_path / 'yard' / 'routes', 'a.csv')
    write(tmp_path / 'lab' / 'routes', 'a.csv')
    bridge.site = 'lab'
    bridge.handlers()['load_route'](Command(5, 'load_route', {'file': 'a.csv'}), 0.0)
    bridge._commands.chains[-1](True, ANSWER)  # no remember file: the bridge's own load_route
    assert rename(bridge, 6, 'a.csv', 'b') == (6, False, LOADED, None)
    bridge.site = 'yard'
    assert rename(bridge, 7, 'a.csv', 'b')[1:3] == (True, 'renamed a.csv to b.csv')


def test_the_name_rule_is_the_answer(bridge):
    assert rename(bridge, 8, 'a.csv', 'Gate Loop') == (8, False, NAME_RULE, None)


def test_a_route_gone_meanwhile_is_no_route(bridge, tmp_path, monkeypatch):
    routes = tmp_path / 'yard' / 'routes'
    write(routes, 'a.csv')
    link = os.link

    def gone(source, target, **kwargs):
        os.unlink(source)  # removed after the checks of the bridge
        return link(source, target, **kwargs)

    monkeypatch.setattr(os, 'link', gone)
    assert rename(bridge, 9, 'a.csv', 'b') == (9, False, 'no route a.csv in yard', None)
    assert os.listdir(routes) == []


def test_a_route_being_loaded_keeps_its_name(bridge, tmp_path):
    routes = tmp_path / 'yard' / 'routes'
    for name in ('a.csv', 'c.csv', 'd.csv'):
        write(routes, name)
    memory = tmp_path / 'last'
    memory.write_text(f'{os.path.realpath(routes / "c.csv")}\n')  # c.csv loaded before
    loaded_a = load(bridge, 10, 'a.csv')  # the path loader reads and processes a.csv
    assert rename(bridge, 11, 'a.csv', 'b') == (11, False, LOADING, None)
    failed_e = load(bridge, 12, 'e.csv')
    loading_e = 'e.csv is being loaded: wait for load_route'
    assert rename(bridge, 13, 'd.csv', 'e') == (13, False, loading_e, None)  # as the new name
    memory.write_text(f'{os.path.realpath(routes / "a.csv")}\n')  # its answer: a.csv loaded
    loaded_a(True, ANSWER)
    assert rename(bridge, 14, 'a.csv', 'b') == (14, False, LOADED, None)
    failed_e(False, ANSWER)  # no e.csv: the path loader refused it
    assert rename(bridge, 15, 'd.csv', 'e')[1:3] == (True, 'renamed d.csv to e.csv')
    assert sorted(os.listdir(routes)) == ['a.csv', 'c.csv', 'e.csv']


def test_a_load_without_an_answer_holds_its_route_until_a_later_load(bridge, tmp_path):
    routes = tmp_path / 'yard' / 'routes'
    for name in ('a.csv', 'c.csv'):
        write(routes, name)
    load(bridge, 16, 'a.csv')(False, None)  # did not answer: the path loader may go on with it
    assert rename(bridge, 17, 'a.csv', 'b') == (17, False, UNANSWERED, None)
    load(bridge, 18, 'x.csv')(False, ANSWER)  # a refused load tells nothing about a.csv
    assert rename(bridge, 19, 'a.csv', 'b') == (19, False, UNANSWERED, None)
    load(bridge, 20, 'c.csv')(True, ANSWER)  # answered in turn: the path loader is past a.csv
    assert rename(bridge, 21, 'a.csv', 'b')[1:3] == (True, 'renamed a.csv to b.csv')


def test_a_load_whose_session_ended_holds_its_route(bridge, tmp_path):
    routes = tmp_path / 'yard' / 'routes'
    for name in ('a.csv', 'c.csv'):
        write(routes, name)
    load(bridge, 22, 'a.csv')  # the session ends: Commands.reset drops the call
    bridge.loads.abandon()
    assert rename(bridge, 23, 'a.csv', 'b') == (23, False, UNANSWERED, None)
    load(bridge, 24, 'c.csv')(True, ANSWER)
    assert rename(bridge, 25, 'a.csv', 'b')[1:3] == (True, 'renamed a.csv to b.csv')


def test_a_load_that_never_went_out_holds_nothing(bridge, tmp_path):
    write(tmp_path / 'yard' / 'routes', 'a.csv')
    bridge._commands.sent = False  # navigation/load_path is not available
    load(bridge, 26, 'a.csv')(False, None)
    assert rename(bridge, 27, 'a.csv', 'b')[1:3] == (True, 'renamed a.csv to b.csv')


@pytest.mark.parametrize('text', [b'\x00', b'/sites/yard/routes/a\x00.csv\n'])
def test_a_nul_in_the_remember_file_is_no_route_known(bridge, tmp_path, text):
    routes = tmp_path / 'yard' / 'routes'
    for name in ('a.csv', 'c.csv'):
        write(routes, name)
    (tmp_path / 'last').write_bytes(text)  # realpath raised: every rename was an internal error
    load(bridge, 28, 'a.csv')(True, ANSWER)  # the bridge's own load_route names the loaded route
    assert rename(bridge, 29, 'a.csv', 'b') == (29, False, LOADED, None)
    assert rename(bridge, 30, 'c.csv', 'd')[1:3] == (True, 'renamed c.csv to d.csv')


def test_a_file_name_with_a_line_break_is_no_route(bridge, tmp_path):
    routes = tmp_path / 'yard' / 'routes'
    write(routes, 'a\n.csv')
    assert list_routes(str(routes)) == []
    refusal = 'file must be a route name like 20261015_093012.csv'
    assert rename(bridge, 31, 'a\n.csv', 'c') == (31, False, refusal, None)  # one line
    assert os.listdir(routes) == ['a\n.csv']
