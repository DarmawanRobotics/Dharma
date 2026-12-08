"""A site's charging point: charging_point.json read tolerantly, written atomically, archived."""

from __future__ import annotations

from datetime import datetime
import json
import math
import os

from dharma_mapping.core.charging_point import (
    ChargingPoint,
    charging_point,
    read_charging_point,
    write_charging_point,
)
from dharma_mapping.core.site_store import SiteStore


def write(path, text: str):
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)


def test_written_then_read_back_with_a_backup(tmp_path):
    path = str(tmp_path / 'charging_point.json')
    write_charging_point(path, ChargingPoint(1.25, -0.5, 1.5), datetime(2026, 12, 8, 10, 0, 0))
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    assert data == {'x': 1.25, 'y': -0.5, 'yaw': 1.5, 'frame': 'map',
                    'marked': '2026-12-08T10:00:00'}  # fmt: skip
    assert read_charging_point(path) == (ChargingPoint(1.25, -0.5, 1.5), '')
    write_charging_point(path, ChargingPoint(2.0, 0.0, 0.0))
    assert read_charging_point(path)[0] == ChargingPoint(2.0, 0.0, 0.0)
    assert os.path.isfile(path + '.bak')


def test_a_missing_file_is_no_point_and_no_problem(tmp_path):
    assert read_charging_point(str(tmp_path / 'charging_point.json')) == (None, '')


def test_broken_files_are_no_point_with_a_problem(tmp_path):
    path = str(tmp_path / 'charging_point.json')
    cases = {
        '{not json': 'charging_point.json: ',
        '[1, 2, 3]': 'charging_point.json: expected an object with x, y and yaw',
        '{"x": 1, "y": 2}': 'charging_point.json: no yaw',
        '{"x": 1, "y": NaN, "yaw": 0}': 'charging_point.json: x, y and yaw must be finite',
        '{"x": true, "y": 0, "yaw": 0}': 'charging_point.json: x, y and yaw must be finite',
        '{"x": 1, "y": 0, "yaw": 0, "frame": "odom"}': "charging_point.json: frame 'odom'",
    }
    for text, problem in cases.items():
        write(path, text)
        point, why = read_charging_point(path)
        assert point is None and why.startswith(problem), (text, why)


def test_unknown_keys_are_ignored_and_yaw_is_wrapped(tmp_path):
    path = str(tmp_path / 'charging_point.json')
    write(path, '{"x": 1, "y": 2, "yaw": 7.0, "note": "by the door"}')
    point, why = read_charging_point(path)
    assert why == '' and (point.x, point.y) == (1.0, 2.0)
    assert point.yaw == math.remainder(7.0, 2 * math.pi)
    assert charging_point(math.inf, 0.0, 0.0) is None
    assert point.text() == f'x 1.000 m, y 2.000 m, yaw {math.degrees(point.yaw):.1f} deg'


def test_the_site_summary_holds_the_point_and_a_reset_archives_it(tmp_path):
    store = SiteStore(str(tmp_path))
    root = store.create('lobby')
    assert not store.has_content('lobby')
    write_charging_point(store.point_path('lobby'), ChargingPoint(1.0, 2.0, 0.5))
    summary = store.summary('lobby')
    assert summary.charging_point == ChargingPoint(1.0, 2.0, 0.5) and summary.problems == []
    assert store.has_content('lobby')  # a pose in the map frame: kept by a reset
    backup = store.archive('lobby')
    assert os.path.isfile(os.path.join(backup, 'charging_point.json'))
    assert store.summary('lobby').charging_point is None
    write(os.path.join(root, 'charging_point.json'), '{"x": 1}')
    summary = store.summary('lobby')
    assert summary.point_problems == ['charging_point.json: no y, yaw']
    assert summary.problems == summary.point_problems
