"""localization/record_tag: one declared tag, waited for, recorded alone (the file read first)."""

from __future__ import annotations

import json
import math
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from harness import BASE_HEIGHT, TAG_IN_MAP, Harness  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from dharma_interfaces.srv import LoadFile, RecordTag  # noqa: E402
from dharma_utils.testing import wait_for  # noqa: E402

DOOR = {'name': 'Door', 'id': 5, 'family': 'tag36h11', 'size': 0.16}
OLD = {'id': 0, 'family': 'tag36h11', 'size': 0.15}


@pytest.fixture
def loc(request, tmp_path):
    name = request.node.name.replace('[', '_').replace(']', '')
    overrides = {
        'sites_dir': str(tmp_path),
        'tag.record_duration_sec': 1.0,
        'tag.record_min_samples': 3,
        'tag.record_wait_sec': 2.0,
        'tag.min_interval_sec': 0.0,
        'leveling.window_sec': 0.3,
    }
    harness = Harness(name, overrides)
    yield harness
    harness.close()


def record(loc, frame: str, timeout: float = 10.0):
    return loc.call(RecordTag, 'localization/record_tag', RecordTag.Request(frame=frame), timeout)


def test_record_tag_waits_for_a_tag_declared_since_and_records_it_alone(loc, tmp_path):
    path = tmp_path / 'site' / 'tags.json'
    path.parent.mkdir()
    path.write_text(json.dumps({'base_map': OLD}))
    request = LoadFile.Request(path='site/tags.json')
    assert loc.call(LoadFile, 'localization/load_tags', request).success
    assert loc.bridge_up()
    path.write_text(json.dumps({'base_map': OLD, 'tag36h11:5': DOOR}))  # the site manager's
    refused = record(loc, 'tag36h11:5')
    assert not refused.success and refused.message.startswith('record_tag refused: not localized')
    assert loc.call(Trigger, 'localization/assume_origin', Trigger.Request()).success
    unknown = record(loc, 'tag36h11:9')
    assert unknown.message == 'record_tag refused: tag36h11:9 is not declared in the tags file'
    started = time.monotonic()
    missing = record(loc, 'tag36h11:5')  # nothing in view: the wait ends it
    assert (missing.success, missing.message) == (
        False,
        'tag36h11:5 not in view closer than 4 m within 2 s',
    )
    assert time.monotonic() - started >= 1.9
    loc.robot.tag_frame = 'tag36h11:5'
    future = loc.client(RecordTag, 'localization/record_tag').call_async(
        RecordTag.Request(frame='tag36h11:5')
    )
    time.sleep(0.8)
    loc.robot.tag_visible = True  # comes into view while record_tag waits
    assert wait_for(future.done, 8.0)
    result = future.result()
    assert result.success, result.message
    assert result.message.startswith('tag36h11:5 recorded from ')
    expected = TAG_IN_MAP[:3, 3] - (0.0, 0.0, BASE_HEIGHT)
    assert [result.x, result.y, result.z] == pytest.approx(list(expected), abs=0.01)
    assert abs(result.yaw) == pytest.approx(math.pi, abs=0.05)  # it faces the robot (-x)
    assert result.samples >= 3 and result.std_m < 0.01
    saved = json.loads(path.read_text())
    assert saved['tag36h11:5']['name'] == 'Door' and saved['tag36h11:5']['x'] == pytest.approx(
        expected[0], abs=0.01
    )
    assert 'x' not in saved['base_map']  # declared, not this recording's
    short = loc.call(RecordTag, 'localization/record_tag',
                     RecordTag.Request(frame='tag36h11:5', timeout_sec=1.5))  # fmt: skip
    assert not short.success and short.message == (
        'record_tag refused: 1.5 s is too short to record over tag.record_duration_sec (1 s)'
    )
    contributors = loc.node.localizer.estimator.contributors
    assert wait_for(lambda: 'tag:tag36h11:5' in contributors, 5.0)  # surveyed, in view: fused
    circular = record(loc, 'tag36h11:5')
    assert not circular.success and circular.circular
    assert circular.message.startswith('record_tag refused: circular: ')
    assert not record(loc, 'tag36h11:9').circular
