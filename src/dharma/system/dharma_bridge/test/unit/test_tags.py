"""Tags of the active site: the state's tags, the args of the tag commands, record_tag's job."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from test_site_jobs import Node

from dharma_bridge.core.state import Snapshot, state_json
from dharma_bridge.core.tags import (
    MAX_STATE_TAGS,
    TagView,
    delete_refusal,
    edit_refusal,
    record_refusal,
    tag_fields,
    tag_view,
)
from dharma_bridge.utils.clients import Clients
from dharma_bridge.utils.tags import DECLARE, RECORD, TagRecordJob
from dharma_interfaces.msg import SiteTag
from dharma_interfaces.srv import RecordTag, SetTag

DOOR = TagView('Door', 'tag36h11:5', 5, 'tag36h11', 0.16, 'dock', True, 1.23456, -2.0, 0.5, 3.0)
OLD = TagView('tag_1', 'tag_1', 1, 'tag36h11', 0.15)


def test_the_state_lists_the_tags_by_name_with_map_poses_of_the_surveyed():
    state = state_json(Snapshot(seq=1, source='handheld', tags=(DOOR, OLD)))
    assert state['tags'] == [
        {'name': 'Door', 'frame': 'tag36h11:5', 'id': 5, 'family': 'tag36h11', 'size': 0.16,
         'role': 'dock', 'surveyed': True, 'x': 1.235, 'y': -2.0, 'yaw': 3.0},
        {'name': 'tag_1', 'frame': 'tag_1', 'id': 1, 'family': 'tag36h11', 'size': 0.15,
         'role': '', 'surveyed': False},
    ]  # fmt: skip
    assert 'tags' not in state_json(Snapshot(seq=1, source='handheld'))  # site/tags not heard
    assert state_json(Snapshot(seq=1, source='handheld', tags=()))['tags'] == []
    many = tuple(TagView(f't{i:03d}', f'f{i}', i, 'tag36h11', 0.1) for i in range(80))
    names = [t['name'] for t in tag_fields(many)['tags']]
    assert len(names) == MAX_STATE_TAGS and names[0] == 't000'


def test_a_tag_without_a_name_goes_by_its_frame():
    msg = SiteTag(frame='tag_1', id=1, family='tag36h11', size=0.15)  # an older site manager
    assert tag_view(msg) == TagView('tag_1', 'tag_1', 1, 'tag36h11', pytest.approx(0.15))
    msg.name, msg.surveyed, msg.x, msg.yaw = 'Lift', True, 2.0, 1.0
    assert tag_view(msg) == TagView('Lift', 'tag_1', 1, 'tag36h11', pytest.approx(0.15), '',
                                    True, 2.0, 0.0, 0.0, 1.0)  # fmt: skip


@pytest.mark.parametrize(
    ('args', 'refusal'),
    [
        ({}, 'name must be 1-48 characters, no line break, no space at the ends'),
        ({'name': 'Door ', 'id': 5, 'size': 0.16}, 'name must be'),
        ({'name': 'Door', 'size': 0.16}, 'id must be a tag36h11 id: an integer 0..586'),
        ({'name': 'Door', 'id': '5', 'size': 0.16}, 'id must be'),
        ({'name': 'Door', 'id': 5}, 'size must be the black square in m: 0.01..2.0'),
        ({'name': 'Door', 'id': 5, 'size': True}, 'size must be'),
        ({'name': 'Door', 'id': 5, 'size': 0.16, 'role': 'charger'}, "role must be '' or 'dock'"),
        ({'name': 'Door', 'id': 5, 'size': 0.16, 'family': 'tag25h9'}, 'family must be tag36h11'),
        ({'name': 'Door', 'id': 5, 'size': 0.16, 'replace': 1}, 'replace must be true or false'),
    ],
)
def test_record_tag_args(args, refusal):
    assert record_refusal(args).startswith(refusal)


def test_good_args_pass_and_null_is_not_given():
    good = {'name': 'Pintu lobi', 'id': 586, 'size': 2, 'role': None, 'family': 'tag36h11'}
    assert record_refusal({**good, 'replace': False}) is None
    assert edit_refusal({'name': 'Door', 'to': 'Lift', 'id': 0, 'size': 0.01, 'role': ''}) is None
    assert edit_refusal({'name': 'Door', 'to': ''}).startswith('to must be 1-48 characters')
    assert edit_refusal({'name': 'Door', 'family': 'aruco_4x4_50'}).startswith('family must')
    assert delete_refusal({'name': 'Door'}) is None and delete_refusal({'name': 7})


def declared(node, role='', surveyed=False):
    tag = SiteTag(frame='tag36h11:5', name='Door', id=5, family='tag36h11', size=0.16)
    tag.role, tag.surveyed = role, surveyed
    node.clients[DECLARE].futures[-1].value = SetTag.Response(success=True, message='ok', tag=tag)


def test_record_tag_declares_then_records_that_frame():
    node = Node()
    request = SetTag.Request(name='Door', id=5, size=0.16)
    job = TagRecordJob(Clients(node), request, 65.0, 0.0)
    assert job.poll(0.1) is None and node.clients[DECLARE].requests == [request]
    declared(node, role='dock')
    assert job.poll(0.2) is None and node.clients[RECORD].requests[0].frame == 'tag36h11:5'
    reply = RecordTag.Response(success=True, message='x', x=1.0, y=2.0, z=0.5, yaw=-1.5)
    reply.samples, reply.std_m, reply.std_yaw = 18, 0.004, math.radians(0.3)
    node.clients[RECORD].futures[-1].value = reply
    ok, msg, data = job.poll(0.3)
    assert ok and msg == 'Door recorded as tag36h11:5 from 18 detections (0.4 cm, 0.3 deg)'
    assert data == {'name': 'Door', 'frame': 'tag36h11:5', 'id': 5, 'family': 'tag36h11',
                    'size': 0.16, 'role': 'dock', 'surveyed': True, 'x': 1.0, 'y': 2.0,
                    'z': 0.5, 'yaw': -1.5}  # fmt: skip


def test_record_tag_answers_within_its_timeout_as_a_whole():
    node = Node()
    job = TagRecordJob(Clients(node), SetTag.Request(name='Door'), 65.0, 0.0)
    declared(node)
    assert job.poll(60.0) is None  # the declaration took 60 s: 5 s are left for the recording
    assert job.poll(64.9) is None
    assert job.poll(65.0) == (
        False,
        'Door declared but not recorded: localization/record_tag did not answer; '
        'record_tag again to record it',
        None,
    )


@pytest.mark.parametrize(
    ('surveyed', 'answer'),
    [
        (False, 'Door declared but not recorded: tag36h11:5 not in view within 10 s; '
                'record_tag again to record it'),
        (True, 'Door not recorded again, its previous pose stays: tag36h11:5 not in view '
               'within 10 s'),
    ],
)  # fmt: skip
def test_a_failed_recording_keeps_the_declaration_and_says_so(surveyed, answer):
    node = Node()
    job = TagRecordJob(Clients(node), SetTag.Request(name='Door'), 65.0, 0.0)
    declared(node, surveyed=surveyed)
    assert job.poll(0.1) is None
    reply = SimpleNamespace(success=False, message='tag36h11:5 not in view within 10 s')
    node.clients[RECORD].futures[-1].value = reply
    assert job.poll(0.2) == (False, answer, None)


def test_a_refused_declaration_records_nothing():
    node = Node(RECORD)
    job = TagRecordJob(Clients(node), SetTag.Request(name='Door'), 65.0, 0.0)
    node.answer(DECLARE, False, 'id 5 is taken by Lift')
    assert job.poll(0.1) == (False, 'id 5 is taken by Lift', None)
    assert node.called() == [DECLARE]
    gone = Node(RECORD)
    job = TagRecordJob(Clients(gone), SetTag.Request(name='Door'), 65.0, 0.0)
    declared(gone)
    assert job.poll(0.1) == (
        False,
        'Door declared but not recorded: localization/record_tag is not available; '
        'record_tag again to record it',
        None,
    )
