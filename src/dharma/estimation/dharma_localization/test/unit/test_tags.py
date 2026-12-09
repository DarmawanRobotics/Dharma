"""Tag files and the record session: review #2, #3."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from dharma_localization.core.tags import (
    RecordLimits,
    RecordSession,
    average,
    load_site_tags,
    merge_tags,
    recordable,
    surveyed,
)
from dharma_utils.math import default_rng, make_transform, quat_from_rpy


def tag(x, y, z=0.5, yaw=0.0):
    return make_transform((x, y, z), quat_from_rpy(-math.pi / 2, 0.0, yaw))


def test_load_is_tolerant(tmp_path):
    assert load_site_tags('') == ({}, [])
    assert load_site_tags(str(tmp_path / 'missing.json')) == ({}, [])
    broken = tmp_path / 'broken.json'
    broken.write_text('{"a": {"x": 1')
    tags, problems = load_site_tags(str(broken))
    assert tags == {} and problems
    partial = tmp_path / 'partial.json'
    pose = {**dict.fromkeys('xyz', 0), 'qx': 0, 'qy': 0, 'qz': 0, 'qw': 1}
    partial.write_text(json.dumps({'a': {'x': 1}, 'b': pose, 'c': {'id': 3}}))
    tags, problems = load_site_tags(str(partial))
    assert list(surveyed(tags)) == ['b'] and len(problems) == 1
    assert set(tags) == {'a', 'b', 'c'} and tags['c'].id == 3


def test_merge_keeps_other_tags_and_backs_up(tmp_path):
    path = tmp_path / 'site' / 'tags.json'
    merged, error = merge_tags(str(path), {'a': tag(1.0, 2.0)})
    assert error == '' and set(merged) == {'a'}
    merged, error = merge_tags(str(path), {'b': tag(3.0, 4.0, yaw=1.0)})
    assert error == '' and set(surveyed(merged)) == {'a', 'b'}
    assert (tmp_path / 'site' / 'tags.json.bak').exists()
    tags, problems = load_site_tags(str(path))
    assert problems == [] and np.allclose(surveyed(tags)['b'], tag(3.0, 4.0, yaw=1.0), atol=1e-6)


def test_merge_keeps_the_declarations(tmp_path):
    path = tmp_path / 'tags.json'
    path.write_text(
        json.dumps({'a': {'id': 1, 'family': 'tag36h11', 'size': 0.2, 'role': 'dock'}})
    )
    merged, error = merge_tags(str(path), {'a': tag(1.0, 2.0)})
    assert error == '' and merged['a'].role == 'dock' and merged['a'].size == 0.2
    assert merged['a'].pose[:2] == pytest.approx((1.0, 2.0))


def test_merge_refuses_to_overwrite_a_corrupt_file(tmp_path):
    """Review #3: a corrupt file is an error, never a crash and never silently replaced."""
    path = tmp_path / 'tags.json'
    path.write_text('not json')
    merged, error = merge_tags(str(path), {'a': tag(1.0, 2.0)})
    assert merged == {} and 'untouched' in error
    assert path.read_text() == 'not json'


def test_merge_reports_unwritable_paths(tmp_path):
    blocker = tmp_path / 'file'
    blocker.write_text('')
    merged, error = merge_tags(str(blocker / 'tags.json'), {'a': tag(0.0, 0.0)})
    assert merged == {} and 'cannot write' in error


def test_recordable_refuses_when_not_localized_or_circular():
    """Review #2: never record anchors in a wrong frame or from themselves."""
    frames = ('base_map', 'dock')
    allowed, reason = recordable(False, set(), frames)
    assert allowed == () and 'not localized' in reason
    allowed, reason = recordable(True, {'tag:base_map', 'tag:dock'}, frames)
    assert allowed == () and 'circular' in reason
    allowed, reason = recordable(True, set(), ())
    assert allowed == () and 'declares no tag' in reason
    allowed, reason = recordable(True, {'origin', 'tag:base_map'}, frames)
    assert allowed == ('dock',) and reason == ''
    assert recordable(True, {'pose_estimate'}, frames) == (frames, '')


def test_session_averages_counts_each_stamp_once_and_rejects_noise():
    session = RecordSession(('a', 'b', 'c'), end_time=2.0, limits=RecordLimits(min_samples=5))
    rng = default_rng(0)
    for i in range(20):
        dx, dy = rng.normal(0.0, 0.005, 2)
        assert session.add('a', tag(1.0 + dx, 2.0 + dy, yaw=0.3), stamp=0.1 * i)
        assert not session.add('a', tag(9.0, 9.0), stamp=0.1 * i)  # same detection again
        session.add('b', tag(rng.normal(0.0, 0.5), 0.0), stamp=0.1 * i)  # far too noisy
    session.add('c', tag(0.0, 0.0), stamp=0.0)
    assert not session.add('unknown', tag(0.0, 0.0), 0.0)
    assert not session.done(1.9) and session.done(2.0)
    good, lines = session.result()
    assert set(good) == {'a'}
    assert good['a'][:3, 3] == pytest.approx([1.0, 2.0, 0.5], abs=0.01)
    assert any('too noisy' in line for line in lines)
    assert any('seen 1 times' in line for line in lines)


def test_average_handles_quaternion_sign_and_yaw_wrap():
    near_pi = [tag(0.0, 0.0, yaw=math.pi - 0.01), tag(0.0, 0.0, yaw=-math.pi + 0.01)]
    avg = average(near_pi)
    assert abs(math.atan2(avg.pose[1, 0], avg.pose[0, 0])) == pytest.approx(math.pi, abs=1e-6)
    assert avg.std_yaw == pytest.approx(0.01, abs=1e-3)
    assert np.allclose(avg.pose[:3, 2], tag(0.0, 0.0, yaw=math.pi)[:3, 2], atol=1e-3)


def test_a_waiting_session_starts_its_window_at_the_first_detection():
    limits = RecordLimits(min_samples=3, max_distance_m=4.0)
    session = RecordSession(('a',), end_time=10.0, limits=limits, window_sec=2.0, wait_sec=10.0)
    assert not session.done(9.9) and not session.add('b', tag(0.0, 0.0), 1.0)
    assert session.add('a', tag(1.0, 2.0), stamp=5.0)  # in view at 5 s: recorded until 7 s
    assert session.end_time == 7.0 and not session.done(6.9) and session.done(7.0)
    for i in range(1, 4):
        session.add('a', tag(1.0, 2.0), stamp=5.0 + 0.1 * i)
    good, _ = session.result()
    assert set(good) == {'a'} and session.averages['a'].samples == 4
    unseen = RecordSession(('a',), end_time=10.0, limits=limits, window_sec=2.0, wait_sec=10.0)
    assert unseen.done(10.0)
    assert unseen.result() == ({}, ['a not in view closer than 4 m within 10 s'])
