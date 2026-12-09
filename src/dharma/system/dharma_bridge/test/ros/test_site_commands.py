"""Site commands in a session: offered, list_sites, the state, load_site and the busy rule."""

from __future__ import annotations

import time

import pytest
from site_fakes import RULE, SiteStack

from dharma_bridge.core.sites import CHANGING, NO_STATUS, SITE_COMMANDS, TAGS, MappingView
from dharma_bridge.core.types import Cause, TypeId
from dharma_utils.testing import wait_for

BUSY = {
    'following': 'a route is running: stop it first',
    'paused': 'a route is running: stop it first',
    'recording': 'a route is being recorded: stop the recording first',
    'docking': 'the robot is docking: wait for it or stop docking first',
    'charging': "the robot's charge task runs (docking)",
    'mapping': 'mapping mall_a: stop mapping first',
}
CHANGES = (
    ('load_site', {'site': 'mall_b'}),
    ('mapping_start', {'site': 'mall_c'}),
    ('rename_site', {'site': 'mall_b', 'to': 'mall_c'}),
    ('delete_site', {'site': 'mall_b'}),
)
LOADED = {'site': 'mall_b', 'localized': False}


@pytest.fixture
def make(ros, request, tmp_path):
    made = []
    name = f's{abs(hash(request.node.name)) % 10**8}'

    def build(**options) -> SiteStack:
        made.append(SiteStack(name, tmp_path, **options))
        return made[-1]

    yield build
    for stack in made:
        stack.close()


def test_offered_without_a_site_manager(make):
    stack = make(manager=False)
    _, welcome = stack.rig.connect()
    assert set(SITE_COMMANDS) <= set(welcome['commands'])


def test_list_sites(make, tmp_path):
    stack = make()
    sites = tmp_path / 'sites'
    for route in ('r1.csv', 'r2.csv', 'Bad.csv'):
        (sites / 'mall_a' / 'routes' / route).write_text('x,y,yaw_deg,dwell_sec\n')
    (sites / 'mall_b' / 'charging_point.json').write_text('{}')
    (sites / '.deleted' / 'old').mkdir(parents=True)
    (sites / 'Not A Site').mkdir()
    pad = stack.connect()
    result = stack.run(pad, 1, 'list_sites')
    assert result['ok'] and result['msg'] == '2 sites'
    first, second = result['data']
    assert isinstance(first.pop('mapped'), float)
    assert first == {'site': 'mall_a', 'active': True, 'map': True, 'routes': 2, 'dock': False}
    assert second == {'site': 'mall_b', 'active': False, 'map': False, 'routes': 0, 'dock': True}


def test_list_sites_without_a_site_manager(make, tmp_path):
    stack = make(manager=False)
    (tmp_path / 'sites' / 'mall_a').mkdir(parents=True)
    pad = stack.connect()
    result = stack.run(pad, 1, 'list_sites')
    entry = {'site': 'mall_a', 'active': False, 'map': False, 'routes': 0, 'dock': False}
    assert result['ok'] and result['data'] == [entry]


def test_state_site(make):
    stack = make()
    pad = stack.connect()
    state = stack.rig.state(pad, where=lambda s: s['site'] == 'mall_a')
    assert 'mapping' not in state
    assert list(state).index('site') == list(state).index('localization') + 2  # loc_msg between


def test_state_without_a_site_manager(make):
    stack = make(manager=False)
    pad = stack.connect()
    state = stack.rig.state(pad)
    assert state['site'] == '' and 'mapping' not in state


def test_state_mapping(make):
    stack = make()
    manager = stack.manager
    pad = stack.connect()
    manager.active, manager.mapping = 'mall_b', True
    manager.publish()
    state = stack.rig.state(pad, where=lambda s: 'mapping' in s)
    assert state['site'] == 'mall_b' and state['mapping'] == {'site': 'mall_b'}
    manager.figures('mall_b', 412, 3, 1234.56)
    state = stack.rig.state(pad, where=lambda s: 'scans' in s.get('mapping', {}))
    assert state['mapping'] == {'site': 'mall_b', 'scans': 412, 'rejected': 3, 'area': 1234.6}
    manager.figures('mall_c', 9, 9, 9.0)  # another site's
    manager.figures('mall_b', 413, 3, 1240.0, active=False)  # stopped
    time.sleep(0.5)
    assert stack.sites.view().mapping == MappingView('mall_b', 412, 3, 1234.6)
    manager.mapping = False
    manager.publish()
    state = stack.rig.state(pad, where=lambda s: 'mapping' not in s)
    assert state['site'] == 'mall_b'


def test_load_site(make):
    stack = make()
    pad = stack.connect()
    stack.rig.send(pad.command(1, 'load_site', {'site': 'mall_b'}))
    first = stack.rig.expect(pad, TypeId.C_NC_NA_1)
    assert first.code == Cause.ACTIVATION_CON  # running first
    result = stack.run(pad, 1, 'load_site', {'site': 'mall_b'})  # the answer, once
    assert result == {'ok': True, 'id': 1, 'msg': 'loaded mall_b', 'data': LOADED}
    assert stack.manager.calls == [('site/load', 'mall_b')]
    assert stack.rig.state(pad, where=lambda s: s['site'] == 'mall_b')


def test_load_site_at_its_start_point(make):
    stack = make()
    pad = stack.connect()
    result = stack.run(pad, 1, 'load_site', {'site': 'mall_b', 'origin': True})
    assert result['msg'] == 'loaded mall_b, localized at its start point'
    assert result['data'] == {'site': 'mall_b', 'localized': True}
    origin = ('localization/assume_origin',)
    assert stack.manager.calls == [('site/load', 'mall_b'), origin]


def test_load_site_not_localized(make):
    stack = make()
    stack.manager.answers['localization/assume_origin'] = (False, 'no odometry on /r/odom\nmore')
    pad = stack.connect()
    result = stack.run(pad, 1, 'load_site', {'site': 'mall_b', 'origin': True})
    assert result == {
        'ok': True,
        'id': 1,
        'msg': 'loaded mall_b, not localized: no odometry on odom',
        'data': LOADED,
    }


def test_load_site_without_assume_origin(make):
    stack = make(services=('site/load',))
    pad = stack.connect()
    result = stack.run(pad, 1, 'load_site', {'site': 'mall_b', 'origin': True})
    assert result['ok'] and result['data'] == LOADED
    assert result['msg'] == (
        'loaded mall_b, not localized: localization/assume_origin is not available'
    )


def test_without_the_site_manager_services(make):
    stack = make(services=('localization/assume_origin',))
    pad = stack.connect()
    result = stack.run(pad, 1, 'load_site', {'site': 'mall_b', 'origin': True})
    assert result == {'ok': False, 'id': 1, 'msg': 'site/load is not available'}
    result = stack.run(pad, 2, 'mapping_start', {'site': 'mall_c'})
    assert result == {'ok': False, 'id': 2, 'msg': 'mapping/start is not available'}
    stack.manager.mapping = True
    stack.manager.publish()
    assert wait_for(lambda: stack.sites.mapping_site == 'mall_a', 2.0)
    result = stack.run(pad, 3, 'mapping_save')
    assert result == {'ok': False, 'id': 3, 'msg': 'mapping/save is not available'}
    result = stack.run(pad, 4, 'mapping_stop', {'save': True})
    assert result == {'ok': False, 'id': 4, 'msg': 'mapping/save is not available'}
    result = stack.run(pad, 5, 'mapping_stop')
    assert result == {'ok': False, 'id': 5, 'msg': 'mapping/stop is not available'}
    assert stack.manager.calls == [] and stack.sites.site == 'mall_a'


def test_load_site_fails(make):
    stack = make()
    stack.manager.answers['site/load'] = (False, 'mapping: call mapping/stop first')
    pad = stack.connect()
    result = stack.run(pad, 2, 'load_site', {'site': 'mall_b', 'origin': True})
    assert result == {'ok': False, 'id': 2, 'msg': 'mapping: call mapping/stop first'}
    assert stack.manager.calls == [('site/load', 'mall_b')]  # no start point without the site
    assert stack.sites.site == 'mall_a'


def test_load_the_active_site(make):
    stack = make()
    manager = stack.manager
    pad = stack.connect()
    result = stack.run(pad, 1, 'load_site', {'site': 'mall_a'})
    data = {'site': 'mall_a', 'localized': False}
    assert result == {
        'ok': True,
        'id': 1,
        'msg': 'mall_a is already the active site',
        'data': data,
    }
    assert manager.calls == []
    result = stack.run(pad, 2, 'load_site', {'site': 'mall_a', 'origin': True})
    assert result['msg'] == 'mall_a localized at its start point'
    assert result['data'] == {'site': 'mall_a', 'localized': True}
    assert manager.calls == [('localization/assume_origin',)]
    manager.answers['localization/assume_origin'] = (False, 'odometry lost at /robot/odom')
    result = stack.run(pad, 3, 'load_site', {'site': 'mall_a', 'origin': True})
    assert result == {'ok': False, 'id': 3, 'msg': 'odometry lost at odom'}


def test_load_site_refusals(make):
    stack = make()
    pad = stack.connect()
    refused = [
        ({'site': 'Mall B'}, RULE),
        ({}, RULE),
        ({'site': True}, RULE),
        ({'site': 'mall_b', 'origin': 'yes'}, 'origin must be true or false'),
        ({'site': 'mall_b', 'origin': None}, 'origin must be true or false'),
        ({'site': 'nowhere'}, 'no site nowhere'),
    ]
    for cid, (args, msg) in enumerate(refused, 1):
        assert stack.run(pad, cid, 'load_site', args) == {'ok': False, 'id': cid, 'msg': msg}
    assert stack.manager.calls == []


def test_without_a_site_manager(make, tmp_path):
    stack = make(manager=False)
    (tmp_path / 'sites' / 'mall_b').mkdir(parents=True)
    pad = stack.connect()
    for cid, (name, args) in enumerate(CHANGES, 1):
        assert stack.run(pad, cid, name, args) == {'ok': False, 'id': cid, 'msg': NO_STATUS}
    not_mapping = 'not mapping: start mapping first'
    assert stack.run(pad, 9, 'mapping_save') == {'ok': False, 'id': 9, 'msg': not_mapping}


def busy(stack, pad, cause: str):
    """Make the robot busy with cause."""
    if cause in ('following', 'paused'):
        stack.navigation(cause.upper())
    elif cause == 'recording':
        assert stack.run(pad, 99, 'record_start')['ok']
    elif cause == 'docking':
        stack.mux.docking = 'docking_node'
        stack.mux.publish()
        assert wait_for(lambda: stack.rig.node._inputs.control.docking_source, 2.0)
    elif cause == 'charging':
        stack.charge('docking')
    else:
        stack.manager.mapping = True
        stack.manager.publish()
        assert wait_for(lambda: stack.sites.mapping_site == 'mall_a', 2.0)


@pytest.mark.parametrize('cause', sorted(BUSY))
def test_busy_rule(make, cause):
    stack = make(routes=cause == 'recording')
    pad = stack.connect()
    busy(stack, pad, cause)
    for cid, (name, args) in enumerate(CHANGES, 1):
        assert stack.run(pad, cid, name, args) == {'ok': False, 'id': cid, 'msg': BUSY[cause]}
    assert stack.manager.calls == []
    assert stack.run(pad, 10, 'list_sites')['ok']  # never blocked
    assert stack.run(pad, 11, 'mapping_stop')['ok']


def test_a_site_change_runs(make):
    stack = make()
    manager = stack.manager
    manager.hold('site/load')
    pad = stack.connect()
    stack.rig.send(pad.command(1, 'load_site', {'site': 'mall_b'}))
    assert wait_for(lambda: manager.calls == [('site/load', 'mall_b')], 3.0)
    refused = [
        ('load_site', {'site': 'mall_b'}),
        ('delete_site', {'site': 'mall_b'}),
        ('rename_site', {'site': 'mall_b', 'to': 'mall_c'}),
        ('mapping_start', {'site': 'mall_c'}),
        ('load_route', {'file': 'a.csv'}),
        ('delete_route', {'file': 'a.csv'}),  # its site may be the next one already
        ('rename_route', {'file': 'a.csv', 'to': 'b'}),
        ('record_start', None),
        ('record_tags', None),
        ('record_dock_pose', None),
        ('clear_dock_pose', None),
    ]
    for cid, (name, args) in enumerate(refused, 2):
        assert stack.run(pad, cid, name, args) == {'ok': False, 'id': cid, 'msg': CHANGING}
    assert stack.run(pad, 20, 'mapping_stop')['msg'] == 'not mapping'  # never blocked
    assert stack.run(pad, 21, 'estop') == {'ok': True, 'id': 21, 'msg': 'e-stop engaged'}
    manager.release('site/load')
    done = stack.run(pad, 1, 'load_site', {'site': 'mall_b'})  # the cached answer
    assert done == {'ok': True, 'id': 1, 'msg': 'loaded mall_b', 'data': LOADED}
    assert stack.run(pad, 22, 'delete_site', {'site': 'mall_a'})['msg'] == 'deleted mall_a'


def test_recording_tags_blocks_a_site_change(make):
    stack = make()
    manager = stack.manager
    manager.hold('localization/record_tags')
    pad = stack.connect()
    stack.rig.send(pad.command(1, 'record_tags'))
    assert wait_for(lambda: manager.calls == [('localization/record_tags',)], 3.0)
    for cid, (name, args) in enumerate(CHANGES, 2):
        assert stack.run(pad, cid, name, args) == {'ok': False, 'id': cid, 'msg': TAGS}
    manager.release('localization/record_tags')
    tags = {'ok': True, 'id': 1, 'msg': 'localization/record_tags done'}
    assert stack.run(pad, 1, 'record_tags') == tags
    assert stack.run(pad, 9, 'load_site', {'site': 'mall_b'})['msg'] == 'loaded mall_b'
