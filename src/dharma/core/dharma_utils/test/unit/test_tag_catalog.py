from __future__ import annotations

import json
import math

import pytest

from dharma_utils.io import SiteTag, read_site_tags, write_site_tags, write_tags
from dharma_utils.io import tag_catalog as catalog
from dharma_utils.io.tag_catalog import TagRefusedError, declare, delete, edit, facing_yaw
from dharma_utils.math import make_transform, quat_from_matrix, quat_from_rpy

POSE = (1.0, 2.0, 0.5, 0.0, 0.0, 0.0, 1.0)


def lobby(**changes) -> SiteTag:
    values = {'frame': 'tag36h11:5', 'id': 5, 'family': 'tag36h11', 'size': 0.16}
    values.update({'name': 'Lobby', 'pose': POSE, **changes})
    return SiteTag(**values)


def tags_of(*tags) -> dict:
    return {t.frame: t for t in tags}


def refused(change, *args, **kwargs) -> str:
    with pytest.raises(TagRefusedError) as error:
        change(*args, **kwargs)
    return str(error.value)


def test_a_new_tag_is_tag36h11_under_the_apriltag_ros_frame():
    change = declare({}, 'Lobby door', 12, 0.16)
    tag = change.tag
    assert (tag.frame, tag.id, tag.family, tag.size, tag.role) == ('tag36h11:12', 12, 'tag36h11',
                                                                   0.16, '')  # fmt: skip
    assert tag.name == 'Lobby door' and tag.pose is None
    assert change.tags == {'tag36h11:12': tag}
    assert change.message == 'Lobby door declared as tag36h11:12'


def test_the_same_name_id_and_size_keeps_the_pose_and_takes_a_role():
    old = tags_of(lobby())
    kept = declare(old, 'Lobby', 5, 0.16)
    assert kept.tags == old and kept.tag.pose == POSE and 'kept' in kept.message
    docked = declare(old, 'Lobby', 5, 0.16, 'dock')
    assert docked.tag.role == 'dock' and docked.tag.pose == POSE


def test_another_id_or_size_for_a_name_needs_replace():
    old = tags_of(lobby())
    assert refused(declare, old, 'Lobby', 6, 0.16) == (
        'Lobby is already tag36h11 id 5, 0.16 m: replace declares it anew'
    )
    assert 'replace' in refused(declare, old, 'Lobby', 5, 0.2)
    anew = declare(old, 'Lobby', 6, 0.2, again=True)
    assert anew.tags == {'tag36h11:6': anew.tag}  # the frame follows the id
    assert (anew.tag.id, anew.tag.size, anew.tag.pose, anew.tag.name) == (6, 0.2, None, 'Lobby')


def test_replace_with_the_same_id_and_size_clears_the_survey():
    """A surveyed tag that corrected the pose is surveyed anew: its pose goes first."""
    again = declare(tags_of(lobby(role='dock')), 'Lobby', 5, 0.16, again=True)
    assert again.tag == lobby(role='dock', pose=None)
    assert again.message == 'Lobby declared anew as tag36h11:5, not surveyed any more'
    unsurveyed = declare(again.tags, 'Lobby', 5, 0.16, again=True)
    assert unsurveyed.message == 'Lobby declared anew as tag36h11:5'


def test_ids_frames_names_and_the_dock_role_are_held_once():
    old = tags_of(lobby(role='dock'), SiteTag('wall', 7, 'tag36h11', 0.1, name='Wall'))
    assert refused(declare, old, 'Door', 5, 0.16) == 'id 5 is taken by Lobby'
    assert refused(declare, old, 'Door', 8, 0.16, 'dock') == 'Lobby is the dock tag: one per site'
    assert refused(edit, old, 'Wall', to='Lobby') == 'Lobby is the name of another tag'
    assert refused(edit, old, 'Wall', tag_id=5) == 'id 5 is taken by Lobby'
    taken = tags_of(SiteTag('tag36h11:9', 3, 'tag36h11', 0.1, name='Odd'))
    assert refused(declare, taken, 'Door', 9, 0.16) == 'frame tag36h11:9 is taken by Odd'
    other_family = tags_of(SiteTag('aruco', 5, 'aruco_4x4_50', 0.1))
    assert declare(other_family, 'Door', 5, 0.16).tag.frame == 'tag36h11:5'


@pytest.mark.parametrize(
    ('args', 'problem'),
    [
        (('', 1, 0.1), 'name must be 1-48 characters, no line break, no space at the ends'),
        ((' Lobby', 1, 0.1), 'name must be'),
        (('a\nb', 1, 0.1), 'name must be'),
        (('x' * 49, 1, 0.1), 'name must be'),
        (('Lobby', 587, 0.1), 'id must be a tag36h11 id: an integer 0..586'),
        (('Lobby', -1, 0.1), 'id must be'),
        (('Lobby', True, 0.1), 'id must be'),
        (('Lobby', 1.0, 0.1), 'id must be'),
        (('Lobby', 1, 0.001), 'size must be the black square in m: 0.01..2.0'),
        (('Lobby', 1, math.nan), 'size must be'),
        (('Lobby', 1, 2.5), 'size must be'),
        (('Lobby', 1, 0.1, 'Dock'), "role must be '' or 'dock'"),
    ],
)
def test_bad_values_are_refused_with_the_rule(args, problem):
    assert refused(declare, {}, *args).startswith(problem)


def test_a_rename_keeps_the_pose_another_id_size_or_family_clears_it():
    old = tags_of(lobby())
    renamed = edit(old, 'Lobby', to='Main door')
    assert renamed.tag == lobby(name='Main door') and renamed.message == 'Main door changed'
    moved = edit(old, 'Lobby', tag_id=6)
    assert moved.tags == {'tag36h11:6': moved.tag} and moved.tag.pose is None
    assert moved.message == 'Lobby changed, not surveyed any more: record it again'
    assert edit(old, 'Lobby', size=0.2).tag.pose is None
    assert edit(old, 'Lobby', role='dock').tag.pose == POSE
    assert edit(old, 'Lobby').message == 'Lobby: nothing to change'
    assert refused(edit, old, 'Lobby', family='aruco_4x4_50') == (
        'family must be tag36h11: the only family'
    )
    assert refused(edit, old, 'Nope', to='x') == 'no tag Nope'


def test_a_hand_named_frame_stays_and_an_unnamed_tag_goes_by_its_frame():
    old = tags_of(SiteTag('charging_dock', 4, 'aruco_4x4_50', 0.15, 'dock', POSE))
    assert declare(old, 'charging_dock', 4, 0.15, again=True).tag.family == 'tag36h11'
    moved = edit(old, 'charging_dock', family='tag36h11', tag_id=9)
    assert moved.tag.frame == 'charging_dock' and moved.tag.pose is None
    assert moved.tag.label == 'charging_dock' and moved.tag.role == 'dock'
    unnamed = edit(tags_of(SiteTag('tag36h11:5', 5, 'tag36h11', 0.16)), 'tag36h11:5', tag_id=6)
    assert unnamed.tag.frame == 'tag36h11:6' and unnamed.tag.name == ''  # goes by its new frame
    assert unnamed.message == 'tag36h11:6 changed'


def test_a_pose_without_declaration_is_adopted_by_its_id():
    """An older tags file (apriltag_ros frames, poses only): record_tag with its id takes it."""
    bare = tags_of(SiteTag('tag36h11:7', pose=POSE), lobby())
    adopted = declare(bare, 'Pintu lobi', 7, 0.16)
    assert adopted.tag == SiteTag('tag36h11:7', 7, 'tag36h11', 0.16, '', POSE, 'Pintu lobi')
    assert adopted.message == 'Pintu lobi declared as tag36h11:7, its pose kept'
    assert declare(bare, 'tag36h11:7', 7, 0.16).tag.pose == POSE  # by its frame as name
    assert declare(bare, 'Pintu lobi', 7, 0.16, again=True).tag.pose is None
    assert refused(edit, bare, 'Lobby', tag_id=7) == (
        'tag36h11:7 holds a pose without declaration: delete it first'
    )


def test_a_renamed_pose_without_declaration_is_adopted_and_never_half_declared():
    """A name or role on such an entry: still adopted; an id or size only through record_tag."""
    bare = tags_of(SiteTag('tag36h11:7', role='dock', pose=POSE, name='Pintu'))
    adopted = declare(bare, 'Pintu', 7, 0.16)
    assert adopted.tag == SiteTag('tag36h11:7', 7, 'tag36h11', 0.16, 'dock', POSE, 'Pintu')
    assert refused(declare, bare, 'Pintu', 8, 0.16) == (
        'Pintu holds a pose without declaration under tag36h11:7: replace declares it anew'
    )
    moved = declare(bare, 'Pintu', 8, 0.16, again=True).tag
    assert (moved.frame, moved.id, moved.pose) == ('tag36h11:8', 8, None)
    for change in ({'tag_id': 7}, {'size': 0.16}, {'family': 'tag36h11'}):
        assert refused(edit, bare, 'Pintu', **change) == (
            'Pintu holds a pose without declaration: record_tag with its id and size declares it'
        )
    assert edit(bare, 'Pintu', to='Pintu lobi', role='').tag.pose == POSE


def test_a_name_is_no_frame_of_another_tag():
    old = tags_of(lobby(), SiteTag('tag_1', 1, 'tag36h11', 0.1, name='Lift'))
    assert refused(declare, old, 'tag36h11:9', 3, 0.16) == (
        'tag36h11:9 is the frame of tag36h11 id 9: choose another name'
    )
    assert refused(declare, old, 'tag_1', 3, 0.16) == (
        'tag_1 is the frame of Lift: choose another name'
    )
    assert refused(edit, old, 'Lobby', to='tag36h11:4').startswith('tag36h11:4 is the frame of')
    assert declare(old, 'tag36h11:3', 3, 0.16).tag.frame == 'tag36h11:3'  # its own frame


def test_delete_removes_the_tag():
    old = tags_of(lobby(), SiteTag('wall', 7, 'tag36h11', 0.1))
    gone = delete(old, 'Lobby')
    assert set(gone.tags) == {'wall'} and gone.tag == lobby() and gone.message == 'Lobby deleted'
    assert refused(delete, old, 'Lobby door') == 'no tag Lobby door'


@pytest.mark.parametrize('yaw', [0.0, 1.2, -2.5])
def test_facing_yaw_is_the_heading_of_the_z_axis(yaw):
    # a wall tag: z (out of the print) horizontal, facing yaw; x right, y up
    m = make_transform((0.0, 0.0, 1.0), quat_from_rpy(math.pi / 2, 0.0, yaw + math.pi / 2))
    pose = (0.0, 0.0, 1.0, *quat_from_matrix(m))
    assert facing_yaw(pose) == pytest.approx(yaw, abs=1e-9)
    flat = (0.0, 0.0, 0.0, *quat_from_rpy(0.0, 0.0, yaw))  # lying flat: its x axis
    assert facing_yaw(flat) == pytest.approx(yaw, abs=1e-9)


def test_names_live_in_the_file_and_old_files_load_without_them(tmp_path):
    path = str(tmp_path / 'tags.json')
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'tag_1': {'id': 1, 'family': 'tag36h11', 'size': 0.15}}, f)
    tags, problems = read_site_tags(path)
    assert not problems and tags['tag_1'].name == '' and tags['tag_1'].label == 'tag_1'
    write_tags(path, {'tag36h11:5': lobby()})
    tags, _ = read_site_tags(path)
    assert tags['tag36h11:5'] == lobby() and tags['tag_1'].pose is None
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'t': {'name': ' x', 'id': 1}}, f)
    tags, problems = read_site_tags(path)
    assert tags['t'].name == '' and 'name must be' in problems[0]


def test_write_site_tags_writes_exactly_the_tags_and_keeps_other_keys(tmp_path):
    path = str(tmp_path / 'tags.json')
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'tag36h11:5': {'id': 5, 'note': 'by the lift', 'x': 9}, 'gone': {'id': 2}}, f)
    write_site_tags(path, {'tag36h11:5': lobby(pose=None)})
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    assert data == {'tag36h11:5': {'note': 'by the lift', 'name': 'Lobby', 'id': 5,
                                   'family': 'tag36h11', 'size': 0.16}}  # fmt: skip
    with pytest.raises(ValueError, match='frame differs'):
        write_site_tags(path, {'other': lobby()})
    assert catalog.TAG36H11_IDS == 587
