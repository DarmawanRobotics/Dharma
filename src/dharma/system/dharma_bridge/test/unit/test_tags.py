"""Tags of the active site: the state's tags, the args of the tag commands, record_tag's job."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from test_site_jobs import Node

from dharma_bridge.core.state import LocalizationView, Snapshot, state_json
from dharma_bridge.core.tags import (
    MAX_STATE_TAGS,
    TagView,
    clean_names,
    delete_refusal,
    edit_refusal,
    record_refusal,
    stored_tags,
    tag_fields,
    tag_seen,
    tag_view,
)
from dharma_bridge.utils.clients import Clients
from dharma_bridge.utils.tags import DECLARE, RECORD, TagRecordJob, tag_judge
from dharma_interfaces.msg import SiteTag
from dharma_interfaces.srv import RecordTag, SetTag
from dharma_utils.io import tag_catalog as catalog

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


def test_tag_seen_names_the_tag_localization_corrects_from_now():
    seen = LocalizationView('localized', 'tag:tag36h11:5', since_correction=0.3)
    assert tag_seen(seen, 0.5, (DOOR, OLD)) == 'Door'  # its name: never the frame or the id
    assert tag_seen(seen, 1.5, (DOOR, OLD)) == ''  # 1.8 s since the correction: out of view

    def loc(state, source, since=0.1):
        return LocalizationView(state, source, since_correction=since)

    assert tag_seen(loc('localized', 'dock'), 0.0, (DOOR,)) == ''  # not a tag
    assert tag_seen(loc('none', 'tag:tag36h11:5'), 0.0, (DOOR,)) == ''  # not localized
    assert tag_seen(loc('localized', 'tag:tag36h11:5', math.inf), 0.0, (DOOR,)) == ''
    assert tag_seen(loc('localized', 'tag:tag36h11:5', math.nan), 0.0, (DOOR,)) == ''
    assert tag_seen(loc('localized', 'tag:tag36h11:9'), 0.0, (DOOR,)) == ''  # not the site's
    assert tag_seen(seen, 0.0, None) == '' and tag_seen(None, 0.0, (DOOR,)) == ''
    unnamed = LocalizationView('localized', 'tag:tag_1', since_correction=0.0)
    assert tag_seen(unnamed, 0.0, (OLD,)) == 'tag_1'  # written by hand: its frame is its name
    state = state_json(Snapshot(seq=1, source='handheld', tag_seen='Door'))
    assert state['tag_seen'] == 'Door'
    assert 'tag_seen' not in state_json(Snapshot(seq=1, source='handheld'))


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
    reply = SetTag.Response(success=True, message='ok', site='lobby', tag=tag)
    node.clients[DECLARE].futures[-1].value = reply


def test_record_tag_declares_then_records_that_frame():
    node = Node()
    request = SetTag.Request(name='Door', id=5, size=0.16)
    job = TagRecordJob(Clients(node), request, 65.0, 0.0)
    assert job.poll(0.1) is None and node.clients[DECLARE].requests == [request]
    declared(node, role='dock')
    assert job.poll(0.2) is None
    sent = node.clients[RECORD].requests[0]
    assert sent.frame == 'tag36h11:5'
    assert sent.timeout_sec == pytest.approx(65.0 - 0.2 - 0.5)  # what is left, less the answer
    reply = RecordTag.Response(success=True, message='x', x=1.0, y=2.0, z=0.5, yaw=-1.5)
    reply.samples, reply.std_m, reply.std_yaw = 18, 0.004, math.radians(0.3)
    node.clients[RECORD].futures[-1].value = reply
    ok, msg, data = job.poll(0.3)
    assert ok and msg == 'Door recorded as tag36h11:5 from 18 detections (0.4 cm, 0.3 deg)'
    assert data == {'name': 'Door', 'frame': 'tag36h11:5', 'id': 5, 'family': 'tag36h11',
                    'size': 0.16, 'role': 'dock', 'surveyed': True, 'x': 1.0, 'y': 2.0,
                    'z': 0.5, 'yaw': -1.5, 'site': 'lobby'}  # fmt: skip


def test_record_tag_answers_within_its_timeout_as_a_whole():
    node = Node()
    job = TagRecordJob(Clients(node), SetTag.Request(name='Door'), 65.0, 0.0)
    declared(node)
    assert job.poll(60.0) is None  # the declaration took 60 s: 5 s are left for the recording
    assert node.clients[RECORD].requests[0].timeout_sec == pytest.approx(4.5)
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


@pytest.mark.parametrize(
    ('surveyed', 'answer'),
    [
        (False, 'Door declared but not recorded: the robot is localized from this tag; localize '
                'again (the dock, another tag or a pose estimate), then record it'),
        (True, 'Door not recorded again, its previous pose stays: the robot is localized from '
               'this tag; record_tag with replace true clears its pose, then localize again (the '
               'dock, another tag or a pose estimate) and record it'),
    ],
)  # fmt: skip
def test_a_circular_refusal_says_how_to_survey_the_tag_anew(surveyed, answer):
    node = Node()
    job = TagRecordJob(Clients(node), SetTag.Request(name='Door'), 65.0, 0.0)
    declared(node, surveyed=surveyed)
    assert job.poll(0.1) is None
    reply = RecordTag.Response(success=False, message='record_tag refused: circular: ...')
    reply.circular = True
    node.clients[RECORD].futures[-1].value = reply
    assert job.poll(0.2) == (False, answer, None)


def test_a_name_with_a_slash_survives_the_path_cleaning():
    """Messages lose their paths (clean), never a part of a tag's name."""
    assert clean_names('Lt2 /Lobby changed', ['Lt2 /Lobby']) == 'Lt2 /Lobby changed'
    assert (
        clean_names('cannot write /home/x/tags.json', ['Lt2 /Lobby']) == 'cannot write tags.json'
    )
    assert clean_names('id 5 is taken by A/B', ['A', 'A/B']) == 'id 5 is taken by A/B'
    judge = tag_judge(['Pintu /2'])
    reply = SimpleNamespace(success=True, message='Pintu /2 declared as tag36h11:2\nmore')
    assert judge(reply) == (True, 'Pintu /2 declared as tag36h11:2')


def test_the_early_check_lets_record_tag_adopt_a_pose_only_entry():
    """site/tags names an undeclared entry after its frame; the site manager adopts it."""
    bare = TagView('tag36h11:7', 'tag36h11:7', -1, '', 0.0, '', True, 1.0, 2.0, 0.5, 3.0)
    tags = stored_tags([bare, DOOR])
    assert tags['tag36h11:7'].declaration() == {} and tags['tag36h11:5'].name == 'Door'
    change = catalog.declare(tags, 'Pintu lobi', 7, 0.16)  # no refusal: the bridge calls
    assert change.tag.frame == 'tag36h11:7' and change.tag.name == 'Pintu lobi'
