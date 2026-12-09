"""Sites on disk: other sites' routes and the site list read outside the lock, a safe rename."""

from __future__ import annotations

import os
from types import SimpleNamespace

import pytest

from dharma_bridge.core.commands import Command
from dharma_bridge.core.lock import Lock
from dharma_bridge.utils import site_files, site_guards
from dharma_bridge.utils.sites import Sites

ROWS = 'x,y,yaw_deg,dwell_sec\n' + ''.join(f'{i * 0.1:.1f},0.0,0,0\n' for i in range(3000))


class Node:
    """The node as Sites sees it: the lock, a log, subscriptions taken and dropped."""

    def __init__(self, lock):
        self.lock = lock
        self.log = SimpleNamespace(info=lambda *_, **__: None, warning=lambda *_, **__: None)

    def guarded(self, callback):
        return callback

    def create_subscription(self, *_args):
        pass


def recorded(out: list, lock, name: str, work):
    """Return work that records whether it ran under the lock."""

    def run(*args):
        out.append((name, lock.held()))
        return work(*args)

    return run


@pytest.fixture
def sites(tmp_path, monkeypatch):
    """Sites of mall_a (active) and mall_b on disk, answers noted with the lock's state."""
    lock, out = Lock(), SimpleNamespace(answers=[], outside=[])

    def finish(_cid: int, ok: bool, msg: str, data=None):
        out.answers.append((lock.held(), ok, msg, data))

    cfg = SimpleNamespace(
        sites_dir=str(tmp_path),
        loaded_route_file=str(tmp_path / 'last_route'),
        long_call_timeout_sec=65.0,
        call_timeout_sec=2.0,
    )
    commands = SimpleNamespace(
        finish=finish,
        routes=SimpleNamespace(site='mall_a', recording=False),
        docking=SimpleNamespace(view=lambda _now: None),
        patrol=SimpleNamespace(running=False),
    )
    link = SimpleNamespace(live=SimpleNamespace())
    inputs = SimpleNamespace(nav=None, control=None, charge='')
    made = Sites(Node(lock), commands, link, inputs, SimpleNamespace(commands=cfg))
    made.site, made._heard = 'mall_a', True
    for site in ('mall_a', 'mall_b'):
        (tmp_path / site / 'routes').mkdir(parents=True)
    (tmp_path / 'mall_b' / 'routes' / 'gate.csv').write_text(ROWS)
    for module, name in (
        (site_guards, 'list_routes'),
        (site_guards, 'route_info'),
        (site_files, 'site_list'),
    ):
        monkeypatch.setattr(module, name, recorded(out.outside, lock, name, getattr(module, name)))
    table = made.handlers({'list_routes': None, 'route_info': None})
    return SimpleNamespace(sites=made, table=table, lock=lock, out=out, link=link)


def test_another_sites_routes_are_read_outside_the_lock(sites):
    with sites.lock:
        sites.table['list_routes'](Command(1, 'list_routes', {'site': 'mall_b'}), 0.0)
        info = Command(2, 'route_info', {'file': 'gate.csv', 'site': 'mall_b'})
        sites.table['route_info'](info, 0.0)
    assert sites.out.outside == [('list_routes', False), ('route_info', False)]
    listed, described = sites.out.answers
    assert listed[:3] == (True, True, '1 routes in mall_b')  # answered under the lock
    assert described[:3] == (True, True, 'gate.csv') and described[3]['points']


def test_the_site_list_is_read_outside_the_lock(sites):
    with sites.lock:
        sites.sites._list_sites(Command(3, 'list_sites', {}), 0.0)
    assert sites.out.outside == [('site_list', False)]
    ((held, ok, msg, data),) = sites.out.answers
    assert held and ok and msg == '2 sites'
    assert [entry['site'] for entry in data] == ['mall_a', 'mall_b'] and data[0]['active']


def test_a_refusal_read_outside_the_lock_is_answered(sites):
    with sites.lock:
        missing = Command(4, 'route_info', {'file': 'none.csv', 'site': 'mall_b'})
        sites.table['route_info'](missing, 0.0)
    assert sites.out.answers == [(True, False, 'none.csv cannot be read', None)]


def test_an_answer_made_outside_the_lock_never_reaches_a_newer_session(sites, monkeypatch):
    read, link = site_guards.route_info, sites.link

    def replaced(*args):  # the ingress opens a new session while the file is read
        link.live = SimpleNamespace()
        return read(*args)

    monkeypatch.setattr(site_guards, 'route_info', replaced)
    with sites.lock:
        info = Command(5, 'route_info', {'file': 'gate.csv', 'site': 'mall_b'})
        sites.table['route_info'](info, 0.0)
    assert sites.out.answers == [], "the old session's answer went to the new one"


def test_a_site_made_meanwhile_is_never_replaced(sites, tmp_path, monkeypatch):
    rename = site_files.rename_no_replace

    def racing(source: str, target: str):  # another program makes the new name first
        os.mkdir(target)
        rename(source, target)

    monkeypatch.setattr(site_files, 'rename_no_replace', racing)
    with sites.lock:
        command = Command(6, 'rename_site', {'site': 'mall_b', 'to': 'mall_c'})
        sites.sites._rename_site(command, 0.0)
    assert sites.out.answers == [(True, False, 'mall_c already exists', None)]
    assert (tmp_path / 'mall_b' / 'routes' / 'gate.csv').is_file()
    assert list((tmp_path / 'mall_c').iterdir()) == []  # os.rename would have replaced it
