"""Mapping, renaming and deleting sites in a session, on disk."""

from __future__ import annotations

import os
import time

import pytest
from rclpy.parameter import Parameter
from site_fakes import RULE, SiteStack

from dharma_bridge.core.sites import NOT_MAPPING

TO_RULE = RULE.replace('site must', 'to must')


@pytest.fixture
def stack(ros, request, tmp_path):
    made = SiteStack(f'm{abs(hash(request.node.name)) % 10**8}', tmp_path)
    yield made
    made.close()


def start(stack, pad, cid: int, site: str = 'mall_c', **args) -> dict:
    return stack.run(pad, cid, 'mapping_start', {'site': site, **args})


def test_map_a_new_site(stack):
    pad = stack.connect()
    result = start(stack, pad, 1)
    msg = 'mapping mall_c: no map yet, 0 tags, 0 routes'
    assert result == {'ok': True, 'id': 1, 'msg': msg, 'data': {'site': 'mall_c'}}
    assert stack.manager.calls == [('mapping/start', 'mall_c', False)]
    state = stack.rig.state(pad, where=lambda s: 'mapping' in s)
    assert state['site'] == 'mall_c' and state['mapping'] == {'site': 'mall_c'}
    assert stack.sites.site == 'mall_c'


def test_map_the_active_site_again(stack, tmp_path):
    archived = tmp_path / 'sites' / 'mall_a' / 'backup-20261209-101010'
    message = f'mapping mall_a: no map yet, 0 tags, 0 routes (previous mall_a moved to {archived})'
    stack.manager.answers['mapping/start'] = (True, message)
    pad = stack.connect()
    result = start(stack, pad, 1, 'mall_a', reset=True)
    assert result['msg'] == (
        'mapping mall_a: no map yet, 0 tags, 0 routes '
        '(previous mall_a moved to backup-20261209-101010)'
    )
    assert start(stack, pad, 2, 'mall_a', reset=False)['ok'] is False  # mapping already
    assert stack.manager.calls == [('mapping/start', 'mall_a', True)]


def test_continue_the_active_site(stack):
    pad = stack.connect()
    assert start(stack, pad, 1, 'mall_a')['data'] == {'site': 'mall_a'}
    assert stack.manager.calls == [('mapping/start', 'mall_a', False)]


def test_mapping_start_refusals(stack):
    pad = stack.connect()
    remap = 'mall_b is not the active site: load it first, or map it again from the start'
    assert start(stack, pad, 1, 'mall_b')['msg'] == remap
    assert start(stack, pad, 2, 'Mall C')['msg'] == RULE
    assert start(stack, pad, 3, reset='yes')['msg'] == 'reset must be true or false'
    assert stack.manager.calls == []
    assert start(stack, pad, 4, 'mall_b', reset=True)['ok']  # from the start: allowed


def test_mapping_start_fails(stack):
    denied = "cannot prepare mall_c: [Errno 13] Permission denied: '/srv/sites/mall_c'"
    stack.manager.answers['mapping/start'] = (False, f'{denied}\ntraceback')
    pad = stack.connect()
    assert start(stack, pad, 1) == {
        'ok': False,
        'id': 1,
        'msg': "cannot prepare mall_c: [Errno 13] Permission denied: 'mall_c'",
    }
    assert stack.sites.site == 'mall_a'
    assert stack.run(pad, 2, 'load_site', {'site': 'mall_b'})['ok']  # no change runs


def test_mapping_save(stack):
    pad = stack.connect()
    assert stack.run(pad, 1, 'mapping_save') == {'ok': False, 'id': 1, 'msg': NOT_MAPPING}
    assert start(stack, pad, 2)['ok']
    saved = {'ok': True, 'id': 3, 'msg': 'map of mall_c saved', 'data': {'site': 'mall_c'}}
    assert stack.run(pad, 3, 'mapping_save') == saved
    stack.manager.answers['mapping/save'] = (False, 'nothing mapped yet')
    assert stack.run(pad, 4, 'mapping_save') == {'ok': False, 'id': 4, 'msg': 'nothing mapped yet'}


def test_mapping_stop_with_save(stack):
    pad = stack.connect()
    assert start(stack, pad, 1)['ok']
    result = stack.run(pad, 2, 'mapping_stop', {'save': True})
    assert result == {
        'ok': True,
        'id': 2,
        'msg': 'map of mall_c saved, mapping stopped',
        'data': {'site': 'mall_c', 'saved': True},
    }
    assert stack.manager.calls[1:] == [('mapping/save',), ('mapping/stop',)]
    state = stack.rig.state(pad, where=lambda s: 'mapping' not in s)
    assert state['site'] == 'mall_c'  # stays the active site


def test_mapping_stop_after_a_failed_save(stack, tmp_path):
    full = f'cannot save in {tmp_path}/sites/mall_c: [Errno 28] No space left on device'
    stack.manager.answers['mapping/save'] = (False, full)
    pad = stack.connect()
    assert start(stack, pad, 1)['ok']
    result = stack.run(pad, 2, 'mapping_stop', {'save': True})
    msg = 'cannot save in mall_c: [Errno 28] No space left on device'
    assert result == {'ok': False, 'id': 2, 'msg': msg}
    assert stack.manager.calls[1:] == [('mapping/save',)] and stack.manager.mapping


def test_a_slow_save_and_stop_are_waited_for(ros, request, tmp_path):
    # the site manager may take its service_timeout_sec (5 s) + 2 s for mapping/save or
    # mapping/stop; here commands.call_timeout_sec is 0.3 s and each answer comes after 1 s
    quick = Parameter('commands.call_timeout_sec', value=0.3)
    stack = SiteStack(f's{abs(hash(request.node.name)) % 10**8}', tmp_path, params=[quick])
    try:
        manager, pad = stack.manager, stack.connect()
        assert start(stack, pad, 1)['ok']
        for name in ('mapping/save', 'mapping/stop'):
            manager.hold(name)
        stack.rig.send(pad.command(2, 'mapping_save'))
        time.sleep(1.0)
        manager.release('mapping/save')
        assert not stack.rig.result(pad, 2).negative
        manager.hold('mapping/save')
        stack.rig.send(pad.command(3, 'mapping_stop', {'save': True}))
        for name in ('mapping/save', 'mapping/stop'):
            time.sleep(1.0)
            manager.release(name)
        done = stack.rig.result(pad, 3)
        assert not done.negative and not manager.mapping
        assert manager.calls[1:] == [('mapping/save',), ('mapping/save',), ('mapping/stop',)]
    finally:
        stack.close()


def test_mapping_stop_without_save(stack):
    pad = stack.connect()
    not_mapping = {'ok': True, 'id': 1, 'msg': 'not mapping', 'data': {'site': '', 'saved': False}}
    assert stack.run(pad, 1, 'mapping_stop', {'save': True}) == not_mapping  # nothing saved
    assert stack.run(pad, 2, 'mapping_stop', {'save': 'no'})['msg'] == 'save must be true or false'
    assert start(stack, pad, 3)['ok']
    result = stack.run(pad, 4, 'mapping_stop')
    assert result['msg'] == 'mapping stopped'
    assert result['data'] == {'site': 'mall_c', 'saved': False}
    assert ('mapping/save',) not in stack.manager.calls


def test_rename_site(stack, tmp_path):
    sites = tmp_path / 'sites'
    (sites / 'mall_b' / 'routes' / 'r.csv').write_text('x,y,yaw_deg,dwell_sec\n')
    pad = stack.connect()
    result = stack.run(pad, 1, 'rename_site', {'site': 'mall_b', 'to': 'mall_d'})
    assert result == {
        'ok': True,
        'id': 1,
        'msg': 'renamed mall_b to mall_d',
        'data': {'site': 'mall_d'},
    }
    assert not (sites / 'mall_b').exists() and (sites / 'mall_d' / 'routes' / 'r.csv').is_file()
    refused = [
        ({'site': 'mall_d', 'to': 'Mall E'}, TO_RULE),
        ({'site': 'mall_d'}, TO_RULE),
        ({'site': 'mall d', 'to': 'mall_e'}, RULE),
        ({'site': 'nowhere', 'to': 'mall_e'}, 'no site nowhere'),
        ({'site': 'mall_a', 'to': 'mall_e'}, 'mall_a is the active site: load another site first'),
        ({'site': 'mall_d', 'to': 'mall_d'}, 'mall_d already has that name'),
        ({'site': 'mall_d', 'to': 'mall_a'}, 'mall_a already exists'),
    ]
    (sites / 'taken').write_text('a file holds the name too')
    refused.append(({'site': 'mall_d', 'to': 'taken'}, 'taken already exists'))
    for cid, (args, msg) in enumerate(refused, 2):
        assert stack.run(pad, cid, 'rename_site', args) == {'ok': False, 'id': cid, 'msg': msg}
    assert (sites / 'mall_d').is_dir() and (sites / 'mall_a').is_dir()


@pytest.mark.skipif(os.geteuid() == 0, reason='root renames in a read-only directory')
def test_rename_site_fails(stack, tmp_path):
    sites = tmp_path / 'sites'
    pad = stack.connect()
    os.chmod(sites, 0o555)
    try:
        result = stack.run(pad, 1, 'rename_site', {'site': 'mall_b', 'to': 'mall_d'})
    finally:
        os.chmod(sites, 0o755)
    assert result == {'ok': False, 'id': 1, 'msg': 'mall_b could not be renamed'}


def test_delete_site(stack, tmp_path):
    sites = tmp_path / 'sites'
    pad = stack.connect()
    deleted = {'ok': True, 'id': 1, 'msg': 'deleted mall_b', 'data': {'site': 'mall_b'}}
    assert stack.run(pad, 1, 'delete_site', {'site': 'mall_b'}) == deleted
    assert not (sites / 'mall_b').exists() and (sites / '.deleted' / 'mall_b' / 'routes').is_dir()
    (sites / 'mall_b').mkdir()
    assert stack.run(pad, 2, 'delete_site', {'site': 'mall_b'})['ok']
    assert (sites / '.deleted' / 'mall_b-1').is_dir()
    listed = stack.run(pad, 3, 'list_sites')
    assert [entry['site'] for entry in listed['data']] == ['mall_a']
    refused = [
        ({'site': 'mall_a'}, 'mall_a is the active site: load another site first'),
        ({'site': 'mall_b'}, 'no site mall_b'),
        ({'site': '.deleted'}, RULE),
        ({}, RULE),
    ]
    for cid, (args, msg) in enumerate(refused, 4):
        assert stack.run(pad, cid, 'delete_site', args) == {'ok': False, 'id': cid, 'msg': msg}


def test_delete_site_fails(stack, tmp_path):
    sites = tmp_path / 'sites'
    (sites / '.deleted').write_text('a file where the trash would be')
    pad = stack.connect()
    result = stack.run(pad, 1, 'delete_site', {'site': 'mall_b'})
    assert result == {'ok': False, 'id': 1, 'msg': 'mall_b could not be deleted'}
    assert (sites / 'mall_b').is_dir()
