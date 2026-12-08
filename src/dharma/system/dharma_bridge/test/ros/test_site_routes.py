"""Route commands with sites: another site's routes read-only, nav_start on the active site's."""

from __future__ import annotations

import os

import pytest
from rig import FakeNavigation
from site_fakes import RULE, SiteStack

from dharma_utils.testing import wait_for

OTHER = 'the loaded route is not of mall_b: load one of its routes first'
ROWS = 'x,y,yaw_deg,dwell_sec\n0,0,0,0\n1,2,0,10\n'


@pytest.fixture
def stack(ros, request, tmp_path):
    made = SiteStack(f'r{abs(hash(request.node.name)) % 10**8}', tmp_path, routes=True)
    yield made
    made.close()


def route(tmp_path, site: str, file: str, mtime: float = 1500.0):
    path = tmp_path / 'sites' / site / 'routes' / file
    path.write_text(ROWS)
    os.utime(path, (mtime, mtime))
    return path


def test_routes_of_another_site(stack, tmp_path):
    route(tmp_path, 'mall_a', 'a1.csv')
    route(tmp_path, 'mall_b', 'b1.csv', 2000.0)
    route(tmp_path, 'mall_b', 'b2.csv', 1000.0)
    pad = stack.connect()
    result = stack.run(pad, 1, 'list_routes', {'site': 'mall_b'})
    assert result['msg'] == '2 routes in mall_b'
    assert result['data'] == [
        {'file': 'b1.csv', 'created': 2000.0},
        {'file': 'b2.csv', 'created': 1000.0},
    ]
    assert stack.run(pad, 2, 'list_routes', {'site': 'mall_a'})['msg'] == '1 routes in mall_a'
    assert stack.run(pad, 3, 'list_routes')['data'] == [{'file': 'a1.csv', 'created': 1500.0}]
    refused = {'ok': False, 'id': 4, 'msg': 'no site nowhere'}
    assert stack.run(pad, 4, 'list_routes', {'site': 'nowhere'}) == refused
    assert stack.run(pad, 5, 'list_routes', {'site': '../mall_b'})['msg'] == RULE


def test_route_info_of_another_site(stack, tmp_path):
    route(tmp_path, 'mall_b', 'b1.csv')
    pad = stack.connect()
    result = stack.run(pad, 1, 'route_info', {'file': 'b1.csv', 'site': 'mall_b'})
    assert result['ok'] and result['msg'] == 'b1.csv'
    assert result['data'] == {
        'file': 'b1.csv',
        'points': [[0.0, 0.0, 0.0], [1.0, 2.0, 10.0]],
        'created': 1500.0,
    }
    missing = stack.run(pad, 2, 'route_info', {'file': 'none.csv', 'site': 'mall_b'})
    assert missing == {'ok': False, 'id': 2, 'msg': 'none.csv cannot be read'}
    path = stack.run(pad, 3, 'route_info', {'file': '../a.csv', 'site': 'mall_b'})
    assert not path['ok'] and path['msg'].startswith('file must be a route name')
    active = stack.run(pad, 4, 'route_info', {'file': 'b1.csv', 'site': 'mall_a'})
    assert active == {'ok': False, 'id': 4, 'msg': 'b1.csv cannot be read'}  # not in mall_a
    rows = ''.join(f'{i * 0.1 + 0.123},{-i * 0.1 - 0.456},0,5\n' for i in range(5000))
    (tmp_path / 'sites' / 'mall_b' / 'routes' / 'big.csv').write_text(ROWS + rows)
    big = stack.run(pad, 5, 'route_info', {'file': 'big.csv', 'site': 'mall_b'})
    assert big == {'ok': False, 'id': 5, 'msg': 'route too large for one answer'}
    missing = stack.run(pad, 6, 'route_info', {'file': 'b1.csv', 'site': 'nowhere'})
    assert missing == {'ok': False, 'id': 6, 'msg': 'no site nowhere'}


def test_load_route_of_the_active_site_only(stack):
    pad = stack.connect()
    refused = stack.run(pad, 1, 'load_route', {'file': 'b1.csv', 'site': 'mall_b'})
    assert refused == {'ok': False, 'id': 1, 'msg': 'mall_b is not the active site: load it first'}
    bad = stack.run(pad, 2, 'load_route', {'file': 'b1.csv', 'site': 'Mall'})
    assert bad['msg'] == RULE
    assert stack.routes.calls == []
    assert stack.run(pad, 3, 'load_route', {'file': 'a1.csv', 'site': 'mall_a'})['ok']
    assert stack.run(pad, 4, 'load_route', {'file': 'a1.csv'})['ok']
    load = ('load', 'mall_a/routes/a1.csv')
    assert stack.routes.calls == [load, load]


def test_route_changes_of_another_site(stack):
    pad, welcome = stack.rig.connect()
    offered = [n for n in ('delete_route', 'rename_route') if n in welcome['commands']]
    if not offered:
        pytest.skip('this bridge cannot delete or rename a route')
    for cid, name in enumerate(offered, 1):
        args = {'file': 'b1.csv', 'to': 'b2', 'site': 'mall_b'}
        msg = 'mall_b is not the active site: load it first'
        assert stack.run(pad, cid, name, args) == {'ok': False, 'id': cid, 'msg': msg}


def test_nav_start_runs_only_a_route_of_the_active_site(stack, tmp_path):
    nav = FakeNavigation(stack.rig)
    remembered = tmp_path / 'last_route'
    remembered.write_text(f'{route(tmp_path, "mall_a", "a1.csv")}\n')
    pad = stack.connect()
    assert stack.run(pad, 1, 'nav_start')['ok']
    assert stack.run(pad, 2, 'load_site', {'site': 'mall_b'})['ok']
    for cid, name in ((3, 'nav_start'), (4, 'nav_resume')):
        assert stack.run(pad, cid, name) == {'ok': False, 'id': cid, 'msg': OTHER}
    assert stack.run(pad, 5, 'nav_pause')['ok'] and stack.run(pad, 6, 'nav_stop')['ok']
    remembered.write_text(str(route(tmp_path, 'mall_b', 'b1.csv')))
    assert stack.run(pad, 7, 'nav_resume')['ok'] and stack.run(pad, 8, 'nav_start')['ok']
    assert nav.calls == ['start', 'pause', 'stop', 'resume', 'start']


def test_nav_start_without_the_remember_file(stack):
    nav = FakeNavigation(stack.rig)
    sites = stack.sites
    stack.routes.waypoints([(0, 0, 0), (1, 0, 0)])
    assert wait_for(lambda: sites._loaded_in == 'mall_a', 2.0)
    pad = stack.connect()
    assert stack.run(pad, 1, 'nav_start')['ok']
    assert stack.run(pad, 2, 'load_site', {'site': 'mall_b'})['ok']
    assert stack.run(pad, 3, 'nav_start') == {'ok': False, 'id': 3, 'msg': OTHER}
    assert stack.run(pad, 4, 'nav_resume') == {'ok': False, 'id': 4, 'msg': OTHER}
    stack.routes.waypoints([(0, 0, 0), (2, 0, 0)])  # a route loaded in mall_b
    assert wait_for(lambda: sites._loaded_in == 'mall_b', 2.0)
    assert stack.run(pad, 5, 'nav_start')['ok']
    assert nav.calls == ['start', 'start']
