"""Sites without ROS: names, cleaned messages, the busy rule, the list, the trash, the guard."""

from __future__ import annotations

import os

import pytest

from dharma_bridge.core.docking import STATES, WORDS
from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.routes import ANSWER_ROOM, remembered_route
from dharma_bridge.core.sites import (
    CHANGING,
    DOCKING,
    DOCKING_STATES,
    RECORDING,
    ROUTE,
    SITE_COMMANDS,
    TAGS,
    TRASH,
    MappingView,
    SiteView,
    busy_refusal,
    clean,
    flag_refusal,
    name_refusal,
    route_refusal,
    site_fields,
    site_list,
    trash_path,
)
from dharma_bridge.core.state import Snapshot, state_json

RULE = 'site must be a site name: a-z 0-9 _ -, 1-48, starting with a-z or 0-9'
OTHER = 'the loaded route is not of mall_a: load one of its routes first'


def make_site(root, name: str, routes=(), mapped=0.0, dock=False):
    site = root / name
    (site / 'routes').mkdir(parents=True)
    for route in routes:
        (site / 'routes' / route).write_text('x,y,yaw_deg,dwell_sec\n0,0,0,0\n1,0,0,0\n')
    if mapped:
        (site / 'map.yaml').write_text('image: map.pgm\n')
        os.utime(site / 'map.yaml', (mapped, mapped))
    if dock:
        (site / 'charging_point.json').write_text('{"x": 0, "y": 0, "yaw": 0}\n')
    return site


def test_seven_commands():
    assert SITE_COMMANDS == (
        'list_sites',
        'load_site',
        'mapping_start',
        'mapping_save',
        'mapping_stop',
        'rename_site',
        'delete_site',
    )


CLEANED = [
    ('saved /home/u/dharma/map/b/map.yaml: 812x640, 1234 m2', 'saved map.yaml: 812x640, 1234 m2'),
    ('previous b moved to /home/u/map/b/backup-1', 'previous b moved to backup-1'),
    ("denied: '/srv/map/b'", "denied: 'b'"),
    ('tags in ~/dharma/map/b/tags.json, kept', 'tags in tags.json, kept'),
    ('the folder /home/u/map/b/ is gone', 'the folder b is gone'),
    ('first line\nsecond /a/b line', 'first line'),
    ('\n  mapping: call mapping/stop first  \nmore', 'mapping: call mapping/stop first'),
    ('a.b/c and x/y and _/z and a~/b stay', 'a.b/c and x/y and _/z and a~/b stay'),
    ('root / and //', 'root / and /'),
    ('', ''),
    (None, ''),
]


@pytest.mark.parametrize(('message', 'cleaned'), CLEANED)
def test_clean(message, cleaned):
    assert clean(message) == cleaned


@pytest.mark.parametrize(
    'nav', ['JOINING', 'FOLLOWING', 'APPROACHING', 'DWELLING', 'PAUSED', 'BLOCKED']
)
def test_a_running_route_is_busy(nav):
    assert busy_refusal(nav, False, '', '', '', None, False, False) == ROUTE


@pytest.mark.parametrize('nav', ['OFF_PATH', 'GOAL_REACHED', 'FAILED', 'INACTIVE', 'NO_PATH', ''])
def test_a_route_that_does_not_run_is_not(nav):
    assert busy_refusal(nav, False, 'idle', '', 'idle', None, False, False) is None


def test_busy_rule_order():
    everything = ('FOLLOWING', True, 'going', 'dock', 'docking', 'mall_b', True, True)
    expected = [
        ROUTE,
        RECORDING,
        DOCKING,  # docking/status
        DOCKING,  # the docking source of control/status alone
        "the robot's charge task runs (docking)",
        'mapping mall_b: stop mapping first',
        CHANGING,
        TAGS,
        None,
    ]
    for step, refusal in enumerate(expected):  # clear the rules one by one, in order
        args = list(everything)
        for index, value in enumerate(('', False, 'idle', '', 'idle', None, False, False)[:step]):
            args[index] = value
        assert busy_refusal(*args) == refusal


@pytest.mark.parametrize('name', sorted(WORDS))
def test_every_docking_phase_is_busy(name):
    # docking/status names phases that neither control/status nor charge_state shows: the
    # planner planning, the settles, an engage or charge hook, the robot's program
    word = WORDS[name]
    busy = busy_refusal('GOAL_REACHED', False, word, '', '', None, False, False)
    assert busy == (None if word in ('idle', 'failed') else DOCKING)


def test_docking_states_are_words_of_docking_status():
    assert set(STATES) - {'idle', 'failed'} == DOCKING_STATES


@pytest.mark.parametrize('value', ['mall_a', 'b-2', '0', 'a' * 48])
def test_site_names(value):
    assert name_refusal('site', value) is None


@pytest.mark.parametrize(
    'value', [None, True, 3, '', 'Mall', 'mall a', '-a', '_a', 'a' * 49, 'mall\n', '../a', 'a/b']
)
def test_not_site_names(value):
    assert name_refusal('site', value) == RULE
    assert name_refusal('to', value) == RULE.replace('site must', 'to must')


@pytest.mark.parametrize('value', ['yes', 1, 0, None, 'true'])
def test_flags_are_booleans(value):
    assert flag_refusal('origin', value) == 'origin must be true or false'
    assert flag_refusal('reset', True) is None and flag_refusal('save', False) is None


def test_site_list(tmp_path):
    root = tmp_path / 'sites'
    make_site(root, 'mall_b', routes=('a.csv', 'b.csv', 'Bad.csv', 'x.txt'), dock=True)
    make_site(root, 'mall_a', routes=('r.csv',), mapped=1765262400.1234)
    (root / 'mall_b' / 'routes' / '.deleted').mkdir()
    make_site(root, 'Bad Name')
    make_site(root / TRASH, 'old')
    (root / 'file').write_text('not a site')
    count, entries = site_list(str(root), 'mall_a')
    assert count == 2
    assert entries == [
        {
            'site': 'mall_a',
            'active': True,
            'map': True,
            'mapped': 1765262400.123,
            'routes': 1,
            'dock': False,
        },
        {'site': 'mall_b', 'active': False, 'map': False, 'routes': 2, 'dock': True},
    ]


def test_site_list_without_a_directory(tmp_path):
    assert site_list(str(tmp_path / 'none'), '') == (0, [])


def test_site_list_thinned_keeps_the_active_site(tmp_path):
    root = tmp_path / 'sites'
    names = [f'site_{n:03d}' for n in range(120)]
    for name in names:
        make_site(root, name)
    count, entries = site_list(str(root), 'site_119')
    assert count == 120 and len(entries) < 120
    assert len(encode_json({'data': entries})) <= ANSWER_ROOM
    assert entries[-1]['site'] == 'site_119' and entries[-1]['active']
    assert [e['site'] for e in entries[:-1]] == names[: len(entries) - 1]  # the first ones
    room = len(encode_json({'data': entries}))
    assert site_list(str(root), 'site_119', room)[1] == entries  # exactly at the room


def test_site_list_thinned_to_the_room(tmp_path):
    root = tmp_path / 'sites'
    for name in ('a', 'b', 'c'):
        make_site(root, name)
    _, entries = site_list(str(root), 'a', room=60)
    assert [e['site'] for e in entries] == ['a']
    assert site_list(str(root), '', room=0)[1] == []


def test_trash_path(tmp_path):
    root = tmp_path / 'sites'
    trash = root / TRASH
    assert trash_path(str(root), 'mall_a') == str(trash / 'mall_a')
    trash.mkdir(parents=True)
    (trash / 'mall_a').mkdir()
    (trash / 'mall_a-1').write_text('a file holds the name too')
    os.symlink(str(tmp_path / 'gone'), str(trash / 'mall_a-2'))  # a dangling link as well
    assert trash_path(str(root), 'mall_a') == str(trash / 'mall_a-3')


def test_trash_path_full(tmp_path, monkeypatch):
    monkeypatch.setattr(os.path, 'lexists', lambda _path: True)
    assert trash_path(str(tmp_path), 'mall_a') is None


@pytest.fixture
def two_sites(tmp_path):
    root = tmp_path / 'sites'
    make_site(root, 'mall_a', routes=('r.csv',))
    make_site(root, 'mall_b', routes=('s.csv',))
    return root


def remember(tmp_path, path) -> str | None:
    """Return the route as the bridge reads it from the path loader's remember file."""
    memory = tmp_path / 'last_route'
    memory.write_text(f'{path}\n')
    return remembered_route(str(memory))


def test_route_of_the_active_site(two_sites, tmp_path):
    remembered = remember(tmp_path, two_sites / 'mall_a' / 'routes' / 'r.csv')
    assert route_refusal('mall_a', str(two_sites), remembered, None) is None
    assert route_refusal('mall_a', str(two_sites), remembered, 'mall_a') is None
    assert route_refusal('', str(two_sites), remembered, '') is None  # no active site


def test_route_of_another_site(two_sites, tmp_path):
    remembered = remember(tmp_path, two_sites / 'mall_b' / 'routes' / 's.csv')
    assert route_refusal('mall_a', str(two_sites), remembered, 'mall_a') == OTHER
    outside = remember(tmp_path, two_sites / 'r.csv')
    assert route_refusal('mall_a', str(two_sites), outside, None) == OTHER


def test_route_that_escapes_by_a_link(two_sites, tmp_path):
    link = two_sites / 'mall_a' / 'routes' / 'link.csv'
    os.symlink(str(two_sites / 'mall_b' / 'routes' / 's.csv'), str(link))
    assert route_refusal('mall_a', str(two_sites), remember(tmp_path, link), None) == OTHER
    dots = two_sites / 'mall_a' / 'routes' / '..' / '..' / 'mall_b' / 'routes' / 's.csv'
    assert route_refusal('mall_a', str(two_sites), remember(tmp_path, dots), None) == OTHER


def test_route_file_missing(two_sites, tmp_path):
    missing = remember(tmp_path, two_sites / 'mall_a' / 'routes' / 'gone.csv')
    assert route_refusal('mall_a', str(two_sites), missing, 'mall_a') == OTHER
    routes = remember(tmp_path, two_sites / 'mall_a' / 'routes')
    assert route_refusal('mall_a', str(two_sites), routes, None) == OTHER  # not a file in it


def test_route_without_the_remember_file(two_sites):
    assert route_refusal('mall_a', str(two_sites), None, None) is None  # nothing loaded seen
    assert route_refusal('mall_a', str(two_sites), None, 'mall_a') is None
    assert route_refusal('mall_a', str(two_sites), None, 'mall_b') == OTHER


def test_route_after_a_site_change(two_sites, tmp_path):
    # the site changed since the last navigation/waypoints: the follower may hold a route of
    # another map, one that navigation/set_path gave it (docking, the planner) too, whatever
    # the remember file says
    remembered = remember(tmp_path, two_sites / 'mall_a' / 'routes' / 'r.csv')
    assert route_refusal('mall_a', str(two_sites), remembered, '') == OTHER
    assert route_refusal('mall_a', str(two_sites), None, '') == OTHER


def test_site_fields():
    assert site_fields(SiteView()) == {'site': ''}
    assert site_fields(SiteView('mall_a')) == {'site': 'mall_a'}
    starting = SiteView('mall_b', MappingView('mall_b'))
    assert site_fields(starting) == {'site': 'mall_b', 'mapping': {'site': 'mall_b'}}
    mapped = SiteView('mall_b', MappingView('mall_b', 412, 3, 1234.5))
    assert site_fields(mapped)['mapping'] == {
        'site': 'mall_b',
        'scans': 412,
        'rejected': 3,
        'area': 1234.5,
    }
    no_area = SiteView('mall_b', MappingView('mall_b', 0, 0, None))
    assert site_fields(no_area)['mapping'] == {'site': 'mall_b', 'scans': 0, 'rejected': 0}


def test_state_with_and_without_sites():
    old = state_json(Snapshot(seq=1, source='handheld'))
    assert 'site' not in old and 'mapping' not in old  # a bridge without sites
    none = state_json(Snapshot(seq=1, source='handheld', site=SiteView()))
    assert none['site'] == '' and 'mapping' not in none
    mapping = SiteView('mall_b', MappingView('mall_b', 12, 0, 3.4))
    state = state_json(Snapshot(seq=1, source='handheld', site=mapping))
    assert state['site'] == 'mall_b'
    assert state['mapping'] == {'site': 'mall_b', 'scans': 12, 'rejected': 0, 'area': 3.4}
    assert list(state).index('site') == list(state).index('localization') + 2  # loc_msg between
