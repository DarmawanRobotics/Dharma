"""A site's docked pose: dock_pose.json read tolerantly, written atomically, cleared, archived."""

from __future__ import annotations

from datetime import datetime
import json
import math
import os

from dharma_mapping.core.dock_pose import clear_dock_pose, read_dock_pose, write_dock_pose
from dharma_mapping.core.site_pose import SitePose
from dharma_mapping.core.site_store import SiteStore


def write(path, text: str):
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)


def test_written_then_read_back_with_a_backup(tmp_path):
    path = str(tmp_path / 'dock_pose.json')
    write_dock_pose(path, SitePose(0.0, 0.0, 0.0), datetime(2026, 12, 9, 3, 5, 0))
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    assert data == {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'frame': 'map',
                    'marked': '2026-12-09T03:05:00'}  # fmt: skip
    assert read_dock_pose(path) == (SitePose(0.0, 0.0, 0.0), '')
    write_dock_pose(path, SitePose(1.5, -0.25, 3.0))
    assert read_dock_pose(path)[0] == SitePose(1.5, -0.25, 3.0)
    assert read_dock_pose(path + '.bak') == (SitePose(0.0, 0.0, 0.0), '')


def test_a_missing_file_is_no_pose_and_no_problem(tmp_path):
    assert read_dock_pose(str(tmp_path / 'dock_pose.json')) == (None, '')


def test_broken_files_are_no_pose_with_a_problem(tmp_path):
    path = str(tmp_path / 'dock_pose.json')
    cases = {
        '{not json': 'dock_pose.json: ',
        '[1, 2, 3]': 'dock_pose.json: expected an object with x, y and yaw',
        '{"x": 1, "y": 2}': 'dock_pose.json: no yaw',
        '{"y": 2}': 'dock_pose.json: no x, yaw',
        '{"x": 1, "y": NaN, "yaw": 0}': 'dock_pose.json: x, y and yaw must be finite',
        '{"x": 1, "y": 0, "yaw": Infinity}': 'dock_pose.json: x, y and yaw must be finite',
        '{"x": "1", "y": 0, "yaw": 0}': 'dock_pose.json: x, y and yaw must be finite',
        '{"x": 1, "y": 0, "yaw": 0, "frame": "odom"}': "dock_pose.json: frame 'odom'",
    }
    for text, problem in cases.items():
        write(path, text)
        pose, why = read_dock_pose(path)
        assert pose is None and why.startswith(problem), (text, why)


def test_written_by_hand_without_marked_and_the_yaw_wrapped(tmp_path):
    path = str(tmp_path / 'dock_pose.json')
    write(path, '{"x": 0.0, "y": 0.0, "yaw": 7.0, "frame": "map"}')
    pose, why = read_dock_pose(path)
    assert why == '' and (pose.x, pose.y) == (0.0, 0.0)
    assert pose.yaw == math.remainder(7.0, 2 * math.pi)
    write(path, '{"x": 2, "y": -1, "yaw": 0}')  # frame map by default
    assert read_dock_pose(path) == (SitePose(2.0, -1.0, 0.0), '')


def test_clear_keeps_a_backup_and_is_false_without_a_file(tmp_path):
    path = str(tmp_path / 'dock_pose.json')
    assert clear_dock_pose(path) is False
    write_dock_pose(path, SitePose(1.0, 2.0, 0.5))
    assert clear_dock_pose(path) is True
    assert not os.path.exists(path)
    assert read_dock_pose(path + '.bak') == (SitePose(1.0, 2.0, 0.5), '')
    assert read_dock_pose(path) == (None, '')
    assert clear_dock_pose(path) is False


def test_the_site_summary_holds_the_docked_pose_and_a_reset_archives_it(tmp_path):
    store = SiteStore(str(tmp_path))
    root = store.create('lab')
    assert not store.has_content('lab')
    write_dock_pose(store.dock_path('lab'), SitePose(0.0, 0.0, 0.0))
    write_dock_pose(store.dock_path('lab'), SitePose(0.1, 0.0, 0.0))  # and a .bak
    summary = store.summary('lab')
    assert summary.dock_pose == SitePose(0.1, 0.0, 0.0)
    assert summary.dock_problems == [] and summary.problems == []
    assert store.has_content('lab')  # only a docked pose: a frame worth keeping
    backup = store.archive('lab')
    assert os.path.isfile(os.path.join(backup, 'dock_pose.json'))
    assert os.path.isfile(os.path.join(backup, 'dock_pose.json.bak'))
    assert not os.path.exists(os.path.join(root, 'dock_pose.json.bak'))
    assert store.summary('lab').dock_pose is None
    write(store.dock_path('lab'), '{"x": 1}')
    summary = store.summary('lab')
    assert summary.dock_pose is None
    assert summary.dock_problems == ['dock_pose.json: no y, yaw']
    assert summary.problems == summary.dock_problems
    assert store.dock_pose('nowhere') == (None, [])
