"""record_tag, edit_tag, delete_tag and the state's tags (fake site manager and localization)."""

from __future__ import annotations

import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from site_fakes import SiteStack

from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.sites import NO_STATUS, TAGS
from dharma_bridge.core.tags import FULL, NO_SITE, NOT_LOCALIZED, TAG_COMMANDS, UNCERTAIN
from dharma_bridge.core.types import TypeId
from dharma_interfaces.msg import LocalizationStatus, SiteTag, SiteTags
from dharma_interfaces.srv import RecordTag, SetTag
from dharma_utils.io import SiteTag as Stored
from dharma_utils.io import tag_catalog as catalog
from dharma_utils.ros import LATCHED
from dharma_utils.testing import wait_for

DOOR = {'name': 'Door', 'id': 5, 'size': 0.16}
POSE = (1.0, 2.0, 0.5, 0.0, 0.0, 0.0, 1.0)


def message(tag: Stored) -> SiteTag:
    msg = SiteTag(frame=tag.frame, name=tag.label, id=tag.id, family=tag.family, role=tag.role)
    msg.size, msg.surveyed = tag.size, tag.pose is not None
    if tag.pose is not None:
        msg.x, msg.y, msg.z = tag.pose[:3]
    return msg


class FakeTags:
    """site/tags and the tag services of the site manager, localization/record_tag (holdable)."""

    def __init__(self, stack: SiteStack, tags=()):
        rig = stack.rig
        self.site = stack.manager.active
        self.tags = {t.frame: t for t in tags}
        self.calls: list = []
        self.recorded = (True, '')  # the next record_tag: (success, message when it fails)
        self.circular = False  # the next failed record_tag is circular
        self.timeouts: list = []  # timeout_sec of every record_tag
        self.held = None  # a Future record_tag awaits
        with rig.paused():
            h = rig.helper
            self.pub = h.create_publisher(SiteTags, 'site/tags', LATCHED)
            group = ReentrantCallbackGroup()
            for name, change in (('declare_tag', self._declare), ('edit_tag', self._edit),
                                 ('delete_tag', self._delete)):  # fmt: skip
                h.create_service(SetTag, f'site/{name}', change, callback_group=group)
            h.create_service(RecordTag, 'localization/record_tag', self._record,
                             callback_group=group)  # fmt: skip
        self.publish()

    def publish(self):
        self.pub.publish(SiteTags(site=self.site, tags=[message(t) for t in self.tags.values()]))

    def _apply(self, name: str, response, change):
        self.calls.append(name)
        try:
            result = change()
        except catalog.TagRefusedError as error:
            response.success, response.message = False, str(error)
            return response
        self.tags = result.tags
        self.publish()
        response.success, response.message, response.tag = (
            True,
            result.message,
            message(result.tag),
        )
        response.site = self.site
        return response

    def _declare(self, r, response):
        role = r.role if r.set_role else None

        def change():
            return catalog.declare(self.tags, r.name, r.id, r.size, role, r.replace)

        return self._apply(f'declare {r.name}', response, change)

    def _edit(self, r, response):
        def change():
            return catalog.edit(self.tags, r.name, r.new_name or None, size=r.size or None)

        return self._apply(f'edit {r.name}', response, change)

    def _delete(self, r, response):
        return self._apply(f'delete {r.name}', response, lambda: catalog.delete(self.tags, r.name))

    async def _record(self, request, response):
        self.calls.append(f'record {request.frame}')
        self.timeouts.append(request.timeout_sec)
        if self.held is not None:
            await self.held
        ok, why = self.recorded
        response.success, response.message = ok, why or f'{request.frame} recorded from 12'
        response.circular = not ok and self.circular
        if ok:
            tag = self.tags[request.frame]
            self.tags[request.frame] = Stored(tag.frame, tag.id, tag.family, tag.size, tag.role,
                                              POSE, tag.name)  # fmt: skip
            self.publish()
            response.x, response.y, response.z, response.yaw = 1.0, 2.0, 0.5, 3.0
            response.samples, response.std_m, response.std_yaw = 12, 0.003, 0.002
        return response


@pytest.fixture
def make(ros, request, tmp_path):
    made = []
    name = f't{abs(hash(request.node.name)) % 10**8}'

    def build(**options) -> SiteStack:
        made.append(SiteStack(name, tmp_path, **options))
        return made[-1]

    yield build
    for stack in made:
        stack.close()


def localized(stack, state=LocalizationStatus.LOCALIZED):
    stack.rig.localization.publish(LocalizationStatus(state=state, source='origin'))
    inputs = stack.rig.node._inputs
    assert wait_for(lambda: inputs.localization is not None, 2.0)


def tags_heard(stack, count: int):
    commands = stack.rig.node._commands.tags
    assert wait_for(lambda: commands.tags is not None and len(commands.tags) == count, 3.0)


def states(stack, pad, seconds: float) -> list:
    """Return every state object the robot sends within seconds."""
    out = []
    for datagram in stack.rig.receive(seconds):
        asdu = pad.open(datagram)
        if asdu is not None and asdu != 'stop' and asdu.type == TypeId.M_RS_NA_1:
            out.append(decode_json(asdu.element))
    return out


def test_offered_and_the_state_lists_the_active_sites_tags(make):
    stack = make()
    pad, welcome = stack.rig.connect()
    assert set(TAG_COMMANDS) <= set(welcome['commands'])
    assert 'tags' not in stack.rig.state(pad)  # no site/tags yet
    FakeTags(stack, [Stored('tag_1', 1, 'tag36h11', 0.15, '', POSE)])
    state = stack.rig.state(pad, where=lambda s: 'tags' in s)
    assert state['tags'] == [{'name': 'tag_1', 'frame': 'tag_1', 'id': 1, 'family': 'tag36h11',
                              'size': 0.15, 'role': '', 'surveyed': True, 'x': 1.0, 'y': 2.0,
                              'yaw': 0.0}]  # fmt: skip
    seen = states(stack, pad, 2.5)  # 10 Hz: the tags go with a few of them only
    carry = [s for s in seen if 'tags' in s]
    assert len(seen) >= 20 and 2 <= len(carry) <= len(seen) // 3, (len(seen), len(carry))


def test_record_tag_needs_good_args_and_the_site_manager(make):
    stack = make(manager=False)
    pad = stack.connect()
    assert stack.run(pad, 1, 'record_tag', {**DOOR, 'id': 600})['msg'].startswith('id must be')
    assert stack.run(pad, 2, 'record_tag', DOOR)['msg'] == NO_STATUS


def test_record_tag_is_refused_before_any_call(make):
    stack = make()
    fake = FakeTags(stack, [Stored('tag36h11:5', 5, 'tag36h11', 0.1, name='Lift')])
    tags_heard(stack, 1)
    pad = stack.connect()
    assert stack.run(pad, 3, 'record_tag', DOOR)['msg'] == NOT_LOCALIZED
    localized(stack, LocalizationStatus.UNCERTAIN)
    assert stack.run(pad, 4, 'record_tag', DOOR)['msg'] == UNCERTAIN
    localized(stack)
    taken = stack.run(pad, 5, 'record_tag', DOOR)
    assert (taken['ok'], taken['msg']) == (False, 'id 5 is taken by Lift')  # site/tags says so
    assert fake.calls == []
    fake.site = 'elsewhere'  # site/tags of another site: the site manager judges
    fake.publish()
    assert wait_for(lambda: stack.rig.node._commands.tags._tags_site == 'elsewhere', 2.0)
    judged = stack.run(pad, 7, 'record_tag', DOOR)
    assert (judged['ok'], judged['msg']) == (False, 'id 5 is taken by Lift')
    assert fake.calls == ['declare Door']
    fake.calls.clear()
    stack.manager.active = ''
    stack.manager.publish()
    assert wait_for(lambda: stack.sites.site == '', 2.0)
    assert stack.run(pad, 6, 'record_tag', {**DOOR, 'id': 6})['msg'] == NO_SITE
    assert fake.calls == []


def test_record_tag_declares_records_and_answers_with_the_saved_tag(make):
    stack = make()
    fake = FakeTags(stack)
    localized(stack)
    pad = stack.connect()
    fake.held = Future()
    stack.rig.send(pad.command(1, 'record_tag', {**DOOR, 'role': 'dock'}))
    assert wait_for(lambda: fake.calls == ['declare Door', 'record tag36h11:5'], 3.0)
    assert stack.run(pad, 2, 'load_site', {'site': 'mall_b'})['msg'] == TAGS  # the busy rule
    assert stack.run(pad, 3, 'record_tag', {**DOOR, 'name': 'Lift', 'id': 7})['msg'] == TAGS
    assert stack.run(pad, 4, 'delete_tag', {'name': 'Door'})['msg'] == TAGS
    fake.held.set_result(True)
    done = stack.rig.result(pad, 1)
    answer = decode_json(done.element)
    assert not done.negative, answer
    assert answer['msg'] == 'Door recorded as tag36h11:5 from 12 detections (0.3 cm, 0.1 deg)'
    assert answer['data'] == {
        'name': 'Door', 'frame': 'tag36h11:5', 'id': 5, 'family': 'tag36h11', 'size': 0.16,
        'role': 'dock', 'surveyed': True, 'x': 1.0, 'y': 2.0, 'z': 0.5, 'yaw': 3.0,
        'site': stack.manager.active,
    }  # fmt: skip
    assert 60.0 < fake.timeouts[0] < 65.0  # localization fits its wait into what is left
    state = stack.rig.state(pad, where=lambda s: s.get('tags') and s['tags'][0]['surveyed'])
    assert state['tags'][0]['name'] == 'Door'


def test_a_failed_recording_keeps_the_declaration(make):
    stack = make()
    fake = FakeTags(stack)
    fake.recorded = (False, 'tag36h11:5 not in view closer than 4 m within 10 s')
    localized(stack)
    pad = stack.connect()
    answer = stack.run(pad, 1, 'record_tag', DOOR)
    assert (answer['ok'], answer['msg']) == (
        False,
        'Door declared but not recorded: tag36h11:5 not in view closer than 4 m within 10 s; '
        'record_tag again to record it',
    )
    assert 'data' not in answer
    state = stack.rig.state(pad, where=lambda s: s.get('tags'))
    assert [(t['name'], t['surveyed']) for t in state['tags']] == [('Door', False)]
    fake.recorded = (True, '')
    again = stack.run(pad, 2, 'record_tag', DOOR)
    assert again['ok'] and again['data']['surveyed']
    assert fake.calls == ['declare Door', 'record tag36h11:5'] * 2


def test_edit_and_delete_answer_with_the_tag(make):
    stack = make()
    fake = FakeTags(stack, [Stored('tag36h11:5', 5, 'tag36h11', 0.16, '', POSE, 'Door')])
    tags_heard(stack, 1)
    pad = stack.connect()
    renamed = stack.run(pad, 1, 'edit_tag', {'name': 'Door', 'to': 'Lobby door'})
    assert (renamed['ok'], renamed['msg']) == (True, 'Lobby door changed')
    assert renamed['data']['name'] == 'Lobby door' and renamed['data']['surveyed']
    assert renamed['data']['site'] == fake.site
    missing = stack.run(pad, 2, 'edit_tag', {'name': 'Door', 'size': 0.2})
    assert (missing['ok'], missing['msg']) == (False, 'no tag Door')  # site/tags says so
    gone = stack.run(pad, 3, 'delete_tag', {'name': 'Lobby door'})
    assert gone == {'ok': True, 'id': 3, 'msg': 'Lobby door deleted',
                    'data': {'name': 'Lobby door', 'frame': 'tag36h11:5',
                             'site': fake.site}}  # fmt: skip
    assert fake.calls == ['edit Door', 'delete Lobby door']
    assert wait_for(lambda: stack.rig.node._commands.tags.tags == (), 3.0)


def test_a_surveyed_tag_that_localizes_the_robot_is_surveyed_anew_with_replace(make):
    """circular: the answer says how; replace clears the pose, the next record_tag records."""
    stack = make()
    fake = FakeTags(stack, [Stored('tag36h11:5', 5, 'tag36h11', 0.16, '', POSE, 'Door')])
    tags_heard(stack, 1)
    localized(stack)
    pad = stack.connect()
    fake.recorded, fake.circular = (False, 'record_tag refused: circular: ...'), True
    kept = stack.run(pad, 1, 'record_tag', DOOR)
    assert not kept['ok'] and kept['msg'].startswith(
        'Door not recorded again, its previous pose stays: the robot is localized from this tag; '
        'record_tag with replace true clears its pose'
    )
    assert fake.tags['tag36h11:5'].pose == POSE
    cleared = stack.run(pad, 2, 'record_tag', {**DOOR, 'replace': True})
    assert cleared['msg'] == (
        'Door declared but not recorded: the robot is localized from this tag; localize again '
        '(the dock, another tag or a pose estimate), then record it'
    )
    assert fake.tags['tag36h11:5'].pose is None  # it corrects the pose no more
    fake.recorded = (True, '')  # localized again elsewhere
    again = stack.run(pad, 3, 'record_tag', DOOR)
    assert again['ok'] and again['data']['surveyed']


def test_a_full_site_takes_no_new_tag(make):
    stack = make()
    many = [Stored(f'tag36h11:{i}', i, 'tag36h11', 0.1, name=f'T{i:02d}') for i in range(50)]
    fake = FakeTags(stack, many)
    tags_heard(stack, 50)
    localized(stack)
    pad = stack.connect()
    assert stack.run(pad, 1, 'record_tag', {**DOOR, 'id': 60})['msg'] == FULL
    again = stack.run(pad, 2, 'record_tag', {'name': 'T05', 'id': 5, 'size': 0.1})
    assert again['ok'] and fake.calls == ['declare T05', 'record tag36h11:5']


def test_record_tag_adopts_a_pose_only_entry_of_an_older_file(make):
    stack = make()
    fake = FakeTags(stack, [Stored('tag36h11:7', pose=POSE)])  # no declaration, a pose
    tags_heard(stack, 1)
    localized(stack)
    pad = stack.connect()
    state = stack.rig.state(pad, where=lambda s: s.get('tags'))
    assert state['tags'][0] == {'name': 'tag36h11:7', 'frame': 'tag36h11:7', 'id': -1,
                                'family': '', 'size': 0.0, 'role': '', 'surveyed': True,
                                'x': 1.0, 'y': 2.0, 'yaw': 0.0}  # fmt: skip
    adopted = stack.run(pad, 1, 'record_tag', {'name': 'Pintu lobi', 'id': 7, 'size': 0.16})
    assert adopted['ok'] and adopted['data']['name'] == 'Pintu lobi'
    assert fake.calls == ['declare Pintu lobi', 'record tag36h11:7']
