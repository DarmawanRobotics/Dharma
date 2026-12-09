"""site/declare_tag, site/edit_tag, site/delete_tag of site_manager_node: tags by their name."""

from __future__ import annotations

import json
import os

from test_site_manager_node import make_rig, write_site  # noqa: F401 (make_rig: a fixture)

from dharma_interfaces.srv import LoadSite, SetTag
from dharma_utils.testing import wait_for

SURVEYED = '{"x": 1, "y": 2, "z": 0.5, "qx": 0, "qy": 0, "qz": 0, "qw": 1}'


def call(rig, service: str, **fields):
    request = SetTag.Request(**fields)
    return rig.call(SetTag, f'site/{service}', request)


def load(rig, site='lobby', tags='{}'):
    root = write_site(rig.sites, site, tags=tags)
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site=site)).success
    assert wait_for(lambda: rig.tags.last is not None and rig.tags.last.site == site, 5.0)
    return os.path.join(root, 'tags.json')


def entries(path) -> dict:
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def site_tags(rig) -> dict:
    return {t.name: t for t in rig.tags.last.tags}


def test_refused_without_a_site_or_with_another_family(make_rig):  # noqa: F811
    rig = make_rig()
    reply = call(rig, 'declare_tag', name='Door', id=5, size=0.16)
    assert (reply.success, reply.message, reply.site) == (
        False, 'no site loaded: load a site first', ''
    )  # fmt: skip
    load(rig)
    reply = call(rig, 'declare_tag', name='Door', id=5, size=0.16, family='aruco_4x4_50')
    assert (reply.success, reply.message) == (False, 'family must be tag36h11: the only family')
    reply = call(rig, 'declare_tag', name='Door', id=600, size=0.16)
    assert not reply.success and reply.message.startswith('id must be a tag36h11 id')


def test_declare_writes_the_file_publishes_site_tags_and_hands_them_over(make_rig):  # noqa: F811
    rig = make_rig()
    path = load(rig)
    handed = len([c for c in rig.robot.calls if c[0] == 'load_tags'])
    reply = call(rig, 'declare_tag', name='Door', id=5, size=0.16, role='dock', set_role=True)
    assert reply.success, reply.message
    assert (reply.message, reply.site) == ('Door declared as tag36h11:5', 'lobby')
    assert (reply.tag.frame, reply.tag.name, reply.tag.id, reply.tag.role) == (
        'tag36h11:5', 'Door', 5, 'dock'
    )  # fmt: skip
    assert entries(path) == {'tag36h11:5': {'name': 'Door', 'id': 5, 'family': 'tag36h11',
                                            'size': 0.16, 'role': 'dock'}}  # fmt: skip
    assert wait_for(lambda: 'Door' in site_tags(rig), 3.0)  # at once, not at the next refresh
    tag = site_tags(rig)['Door']
    assert (tag.frame, tag.family, tag.surveyed) == ('tag36h11:5', 'tag36h11', False)
    loads = [c for c in rig.robot.calls if c[0] == 'load_tags']
    assert len(loads) == handed + 1 and loads[-1][1] == path  # localization reads it again
    kept = call(rig, 'declare_tag', name='Door', id=5, size=0.16)
    assert (kept.success, kept.message, kept.tag.role) == (True, 'Door kept as tag36h11:5', 'dock')
    other = call(rig, 'declare_tag', name='Door', id=6, size=0.16)
    assert not other.success and 'replace declares it anew' in other.message
    taken = call(rig, 'declare_tag', name='Side', id=5, size=0.16)
    assert (taken.success, taken.message) == (False, 'id 5 is taken by Door')
    anew = call(rig, 'declare_tag', name='Door', id=6, size=0.16, replace=True)
    assert anew.success and anew.tag.frame == 'tag36h11:6' and set(entries(path)) == {'tag36h11:6'}
    same = call(rig, 'declare_tag', name='Door', id=6, size=0.16, replace=True)
    assert (same.success, same.message) == (True, 'Door declared anew as tag36h11:6')


def test_edit_and_delete_by_name(make_rig):  # noqa: F811
    rig = make_rig()
    old = '{"tag_1": {"id": 1, "family": "tag36h11", "size": 0.15, ' + SURVEYED[1:] + '}'
    path = load(rig, tags=old)
    assert site_tags(rig)['tag_1'].surveyed  # an old entry goes by its frame
    renamed = call(rig, 'edit_tag', name='tag_1', new_name='Lift')
    assert (renamed.success, renamed.message) == (True, 'Lift changed')
    assert renamed.tag.surveyed and entries(path)['tag_1']['name'] == 'Lift'
    assert entries(path)['tag_1']['x'] == 1  # a new name keeps the pose
    resized = call(rig, 'edit_tag', name='Lift', size=0.2)
    assert resized.message == 'Lift changed, not surveyed any more: record it again'
    assert 'x' not in entries(path)['tag_1'] and not resized.tag.surveyed
    assert wait_for(lambda: not site_tags(rig)['Lift'].surveyed, 3.0)
    missing = call(rig, 'delete_tag', name='Door')
    assert (missing.success, missing.message) == (False, 'no tag Door')
    gone = call(rig, 'delete_tag', name='Lift')
    assert (gone.success, gone.message, gone.tag.frame) == (True, 'Lift deleted', 'tag_1')
    assert entries(path) == {}
    assert wait_for(lambda: not rig.tags.last.tags, 3.0)


def test_a_broken_file_is_left_alone(make_rig):  # noqa: F811
    rig = make_rig()
    path = load(rig, tags='{"t": {"id": "seven"}}')
    reply = call(rig, 'declare_tag', name='Door', id=5, size=0.16)
    assert not reply.success and reply.message.startswith('tags.json has problems, fix it first')
    assert entries(path) == {'t': {'id': 'seven'}}
