from __future__ import annotations

import json
import os

import pytest

from dharma_utils.io import (
    SITES_DIR,
    TAG_KEYS,
    SiteLayout,
    SiteTag,
    locked,
    read_site_tags,
    write_tag_poses,
    write_tags,
)

POSE = (1.0, 2.0, 0.5, 0.0, 0.0, 0.0, 1.0)
DECLARED = {'id': 7, 'family': 'tag36h11', 'size': 0.16, 'role': 'dock'}


def write_file(path, data):
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(data, f)


def test_sites_dir_is_one_default_under_the_home_directory():
    root = SiteLayout(SITES_DIR, 'lobby').root
    assert root == os.path.join(os.path.expanduser('~'), 'dharma', 'map', 'lobby')


def test_a_round_trip_keeps_the_declarations(tmp_path):
    path = str(tmp_path / 'tags.json')
    tag = SiteTag('dock_7', id=7, family='tag36h11', size=0.16, role='dock', pose=POSE)
    write_tags(path, {'dock_7': tag})
    tags, problems = read_site_tags(path)
    assert not problems
    assert tags == {'dock_7': tag}


def test_writing_poses_only_keeps_the_declarations(tmp_path):
    path = str(tmp_path / 'tags.json')
    write_file(path, {'dock_7': DECLARED, 'wall_2': {'id': 2, 'family': 'tag36h11'}})
    moved = (3.0, 4.0, 0.5, 0.0, 0.0, 0.0, 1.0)
    write_tags(path, {'dock_7': moved})  # the localization recorder writes poses only
    tags, problems = read_site_tags(path)
    assert not problems
    assert tags['dock_7'] == SiteTag('dock_7', **DECLARED, pose=moved)
    assert tags['wall_2'] == SiteTag('wall_2', id=2, family='tag36h11')  # declared, unsurveyed
    with open(path, encoding='utf-8') as f:
        assert f.read().count('"x"') == 1


def test_a_surveyed_tag_left_out_keeps_its_declaration_without_pose(tmp_path):
    path = str(tmp_path / 'tags.json')
    write_tags(path, {'dock_7': SiteTag('dock_7', **DECLARED, pose=POSE), 'old': POSE})
    write_tags(path, {})
    tags, _ = read_site_tags(path)
    assert tags == {'dock_7': SiteTag('dock_7', **DECLARED)}


def test_other_keys_of_an_entry_are_kept(tmp_path):
    path = str(tmp_path / 'tags.json')
    write_file(path, {'a': {'id': 1, 'note': 'by the lift'}})
    write_tags(path, {'a': POSE})
    with open(path, encoding='utf-8') as f:
        assert json.load(f)['a']['note'] == 'by the lift'


def test_a_file_with_poses_only_still_reads(tmp_path):
    path = str(tmp_path / 'tags.json')
    write_file(path, {'base_map': dict(zip(TAG_KEYS, POSE))})
    tags, problems = read_site_tags(path)
    assert not problems
    assert tags == {'base_map': SiteTag('base_map', pose=POSE)}
    assert tags['base_map'].id == -1 and tags['base_map'].family == ''


def test_an_unsurveyed_entry_is_declared_with_no_pose_and_no_problem(tmp_path):
    path = str(tmp_path / 'tags.json')
    write_file(path, {'dock_7': DECLARED})
    tags, problems = read_site_tags(path)
    assert tags == {'dock_7': SiteTag('dock_7', **DECLARED)}
    assert tags['dock_7'].pose is None and not problems


def test_an_unknown_family_is_a_problem(tmp_path):
    path = str(tmp_path / 'tags.json')
    write_file(path, {'a': {'id': 1, 'family': 'DICT_4X4_50'}})
    tags, problems = read_site_tags(path)
    assert tags['a'].family == '' and tags['a'].id == 1
    assert len(problems) == 1 and 'DICT_4X4_50' in problems[0]


@pytest.mark.parametrize(
    'family',
    ['tag16h5', 'tag25h9', 'tag36h10', 'tag36h11', 'aruco_4x4_50', 'aruco_7x7_1000',
     'aruco_original', 'aruco_mip_36h12'],
)  # fmt: skip
def test_every_documented_family_is_known(tmp_path, family):
    path = str(tmp_path / 'tags.json')
    write_file(path, {'a': {'id': 1, 'family': family}})
    tags, problems = read_site_tags(path)
    assert problems == [] and tags['a'].family == family


@pytest.mark.parametrize(
    ('entry', 'word'),
    [
        ({'id': 'seven'}, 'id'),
        ({'id': -2}, 'id'),
        ({'size': 0}, 'size'),
        ({'size': 'big'}, 'size'),
        ({'role': 'charger'}, 'role'),
        ({'x': 1.0}, 'pose'),
        ([1, 2], 'object'),
    ],
)
def test_invalid_fields_are_named_problems(tmp_path, entry, word):
    path = str(tmp_path / 'tags.json')
    write_file(path, {'a': entry})
    _, problems = read_site_tags(path)
    assert len(problems) == 1 and word in problems[0] and "'a'" in problems[0]


def test_write_tags_rejects_a_bad_site_tag(tmp_path):
    path = str(tmp_path / 'tags.json')
    with pytest.raises(ValueError):
        write_tags(path, {'a': SiteTag('a', family='DICT_4X4_50')})
    with pytest.raises(ValueError):
        write_tags(path, {'a': SiteTag('b')})  # the key is the frame


def test_write_tag_poses_writes_only_the_tags_still_held_as_recorded(tmp_path):
    """A recording ends: a tag deleted, moved or resized meanwhile gets no pose (no zombie)."""
    path = str(tmp_path / 'tags.json')
    old = {'a': {**DECLARED, 'note': 'x'}, 'b': {'id': 8}, 'c': {'id': 9, 'size': 0.1}, 'd': {}}
    write_file(path, {**old, 'd': dict(zip(TAG_KEYS, POSE))})
    held, _ = read_site_tags(path)
    write_file(path, {'a': old['a'], 'c': {'id': 9, 'size': 0.2}, 'd': dict(zip(TAG_KEYS, POSE))})
    new = (5.0, 6.0, 0.5, 0.0, 0.0, 0.0, 1.0)
    left = write_tag_poses(path, dict.fromkeys('abcd', new), held)
    assert left == ['b', 'c']  # b deleted, c resized while recording
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    assert data['a'] == {**DECLARED, 'note': 'x', **dict(zip(TAG_KEYS, new))}
    assert data['c'] == {'id': 9, 'size': 0.2} and data['d']['x'] == 5.0 and 'b' not in data
    assert write_tag_poses(path, {'b': new}, held) == ['b']
    write_file(path, {'a': {'id': 'seven'}})
    with pytest.raises(ValueError, match='id must be'):
        write_tag_poses(path, {'a': new}, held)


def test_locked_holds_the_directory_of_a_file(tmp_path):
    import fcntl

    path = str(tmp_path / 'tags.json')
    with locked(path):
        fd = os.open(str(tmp_path), os.O_RDONLY)
        try:
            with pytest.raises(BlockingIOError):  # another holder waits
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        finally:
            os.close(fd)
    fd = os.open(str(tmp_path), os.O_RDONLY)
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)  # free again
    os.close(fd)
