"""In-process node tests: leveled bridge, tags, record_tags while TF flows, path guard."""

from __future__ import annotations

import json
import math
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from harness import BASE_HEIGHT, START_TILT, TAG_IN_MAP, Harness  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_interfaces.srv import LoadFile  # noqa: E402
from dharma_utils.math import (  # noqa: E402
    Pose2D,
    make_transform,
    quat_from_matrix,
    quat_from_rpy,
    tilt_of,
)
from dharma_utils.ros.convert import transform_to_matrix  # noqa: E402
from dharma_utils.testing import Collector, wait_for  # noqa: E402

NONE, LOCALIZED = LocalizationStatus.NONE, LocalizationStatus.LOCALIZED


@pytest.fixture
def loc(request, tmp_path):
    name = request.node.name.replace('[', '_').replace(']', '')
    harness = Harness(
        name,
        {
            'sites_dir': str(tmp_path),
            'tag.record_duration_sec': 1.0,
            'tag.record_min_samples': 3,
            'tag.min_interval_sec': 0.0,
            'leveling.window_sec': 0.3,
        },
    )
    yield harness
    harness.close()


def lookup(loc, target, source):
    try:
        return transform_to_matrix(loc.buffer.lookup_transform(target, source, Time()).transform)
    except Exception:
        return None


def test_bridge_levels_odom_and_reset_clears(loc):
    """O1: odom is gravity-aligned; base_link at start sits at the odom origin."""
    assert wait_for(lambda: loc.state() == NONE, 5.0)
    assert loc.bridge_up()
    assert loc.node.odometry.bridge.leveled
    assert wait_for(lambda: lookup(loc, 'odom', 'base_link') is not None, 5.0)
    odom_base = lookup(loc, 'odom', 'base_link')
    assert np.allclose(odom_base[:3, 3], 0.0, atol=1e-3)
    assert tilt_of(odom_base) == pytest.approx(START_TILT, abs=0.01)
    assert loc.call(Trigger, 'localization/assume_origin', Trigger.Request()).success
    assert wait_for(lambda: loc.state() == LOCALIZED, 3.0)
    assert loc.status.last.source == 'origin'
    result = loc.call(Trigger, 'localization/reset', Trigger.Request())
    assert result.success and 'origin' in result.message
    assert wait_for(lambda: loc.state() == NONE, 3.0)


def test_record_tags_keeps_tf_flowing_and_relocalizes(loc, tmp_path):
    """L2 + #2: record refuses when not localized; while it runs map->odom keeps coming."""
    path = tmp_path / 'site' / 'tags.json'
    path.parent.mkdir()
    path.write_text(json.dumps({'base_map': {'id': 0, 'family': 'tag36h11', 'size': 0.15}}))
    request = LoadFile.Request(path='site/tags.json', create=True)
    loaded = loc.call(LoadFile, 'localization/load_tags', request)
    assert loaded.success and '0 tag(s) surveyed of 1' in loaded.message, loaded.message
    assert loc.node.tag_input.timer.is_canceled()  # declared, none surveyed: no tag poll
    assert loc.bridge_up()
    refused = loc.call(Trigger, 'localization/record_tags', Trigger.Request())
    assert not refused.success and 'not localized' in refused.message
    with loc.robot.lock:
        loc.robot.robot = Pose2D(0.3, -0.2, 0.25)
    assert wait_for(lambda: abs(loc.node.odom_base().yaw - 0.25) < 1e-3, 3.0)  # odometry caught up
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.pose.pose.position.x, pose.pose.pose.position.y = 0.3, -0.2
    pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(0.125), math.cos(0.125)
    publisher = loc.probe.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
    assert wait_for(lambda: publisher.get_subscription_count() > 0, 3.0)
    publisher.publish(pose)
    assert wait_for(lambda: loc.state() == LOCALIZED, 3.0)
    assert loc.status.last.source == 'pose_estimate'
    loc.robot.tag_visible = True
    stamps = []
    tf = Collector(loc.probe, TFMessage, '/tf', 100)
    client = loc.client(Trigger, 'localization/record_tags')
    assert wait_for(client.service_is_ready, 3.0)
    future = client.call_async(Trigger.Request())
    started = time.monotonic()
    assert wait_for(future.done, 8.0)
    for msg in list(tf.messages):
        stamps += [t.header.stamp for t in msg.transforms if t.child_frame_id == 'odom']
    result = future.result()
    assert result.success, result.message  # the recording polled the declared tag
    assert not loc.node.tag_input.timer.is_canceled()  # now surveyed: polled for good
    assert time.monotonic() - started >= 0.9
    assert len(stamps) >= 10, 'map->odom stopped while recording'
    saved = json.loads(path.read_text())['base_map']
    assert saved['id'] == 0 and saved['size'] == 0.15  # the declaration stays
    # map z is measured from base_link at start (odom origin), 0.35 m above the floor
    expected = TAG_IN_MAP[:3, 3] - (0.0, 0.0, BASE_HEIGHT)
    assert [saved[k] for k in 'xyz'] == pytest.approx(list(expected), abs=0.01)
    # odometry restarts elsewhere: the tag in view localizes again (auto_localize)
    loc.robot.tag_visible = False
    time.sleep(0.6)  # the last detection gets older than tag.max_age_sec
    loc.node.on_restart(None)
    assert wait_for(lambda: loc.state() == NONE, 3.0)
    with loc.robot.lock:
        loc.robot.robot = Pose2D(0.5, 0.3, -0.2)
    loc.robot.tag_visible = True
    assert wait_for(lambda: loc.state() == LOCALIZED, 5.0)
    assert loc.status.last.source == 'tag:base_map'
    estimator = loc.node.localizer.estimator
    target = Pose2D(0.5, 0.3, -0.2)
    assert wait_for(lambda: estimator.base_pose().distance(target) < 0.02, 3.0)
    assert estimator.base_pose().yaw == pytest.approx(-0.2, abs=0.01)
    circular = loc.call(Trigger, 'localization/record_tags', Trigger.Request())
    assert not circular.success and 'circular' in circular.message


def test_load_tags_path_guard_and_corrupt_file(loc, tmp_path):
    """#12: paths outside sites_dir are refused; #3: a corrupt file never crashes the node."""
    outside = loc.call(LoadFile, 'localization/load_tags',
                       LoadFile.Request(path='../evil/tags.json', create=True))  # fmt: skip
    assert not outside.success and 'outside' in outside.message
    assert not (tmp_path.parent / 'evil').exists()
    absolute = loc.call(LoadFile, 'localization/load_tags', LoadFile.Request(path='/tmp/x.json'))
    assert not absolute.success
    empty = loc.call(LoadFile, 'localization/load_tags', LoadFile.Request(path=' '))
    assert not empty.success
    broken = tmp_path / 'broken' / 'tags.json'
    broken.parent.mkdir()
    broken.write_text('{"base_map": ')
    loaded = loc.call(LoadFile, 'localization/load_tags', LoadFile.Request(path=str(broken)))
    assert loaded.success and '0 tag(s)' in loaded.message and 'problem' in loaded.message
    assert loc.bridge_up()
    assert loc.call(Trigger, 'localization/assume_origin', Trigger.Request()).success
    loc.robot.tag_visible = True
    recorded = loc.call(Trigger, 'localization/record_tags', Trigger.Request())
    assert not recorded.success and 'declares no tag' in recorded.message
    assert broken.read_text() == '{"base_map": '
    start = loc.call(Trigger, 'localization/start', Trigger.Request())
    assert not start.success and 'no tags' in start.message


def test_tags_file_with_tilde_is_expanded(tmp_path, monkeypatch):
    """#11: ~ in tags_file is the home directory, not a literal '~' directory."""
    monkeypatch.setenv('HOME', str(tmp_path))
    site = tmp_path / 'site'
    site.mkdir()
    pose = dict(zip('xyz', TAG_IN_MAP[:3, 3].tolist()))
    (site / 'tags.json').write_text(json.dumps({'base_map': {**pose, 'qx': 0, 'qy': 0, 'qz': 0,
                                                             'qw': 1}}))  # fmt: skip
    harness = Harness('tilde', {'sites_dir': str(tmp_path), 'tags_file': '~/site/tags.json'})
    try:
        assert harness.node.tag_files.path == str(site / 'tags.json')
        assert set(harness.node.localizer.tags) == {'base_map'}
    finally:
        harness.close()


def test_assume_start_origin_only_at_the_first_start(tmp_path):
    """After an odometry restart the old origin is no map frame: stay NONE (safer)."""
    harness = Harness('origin_once', {'sites_dir': str(tmp_path), 'assume_start_origin': True,
                                      'leveling.window_sec': 0.3})  # fmt: skip
    try:
        assert wait_for(lambda: harness.state() == LOCALIZED, 10.0)
        assert harness.status.last.source == 'origin'
        harness.node.on_restart(None)
        assert wait_for(lambda: harness.state() == NONE, 3.0)
        assert wait_for(lambda: not harness.node.odometry.relevel, 5.0)  # bridge leveled again
        time.sleep(0.3)
        assert harness.state() == NONE
    finally:
        harness.close()


def test_imu_is_read_only_while_leveling(tmp_path):
    """Once the bridge is up the IMU subscription goes; an odometry restart brings it back."""
    harness = Harness('imu_release', {'sites_dir': str(tmp_path), 'leveling.window_sec': 0.3})
    try:
        topic = harness.topic('livox/imu')

        def readers() -> int:
            return harness.node.count_subscribers(topic)

        assert harness.bridge_up()
        assert wait_for(lambda: readers() == 0, 3.0)  # leveled: no 200 Hz samples dropped
        harness.node.on_restart(None)
        assert wait_for(lambda: readers() == 1, 3.0)  # levels again from fresh samples
        assert wait_for(lambda: not harness.node.odometry.relevel, 5.0)
        assert wait_for(lambda: readers() == 0, 3.0)
    finally:
        harness.close()


def test_imu_mounted_on_its_side_levels_through_its_tf(tmp_path):
    """A4: IMU samples are turned by the TF of their header frame into the LIO body axes."""
    # not a half turn: its inverse differs, so a rotation applied the wrong way round fails
    on_its_side = make_transform((0.0, 0.0, -0.05), quat_from_rpy(math.pi / 2, 0.0, math.pi / 3))
    values = {'sites_dir': str(tmp_path), 'leveling.window_sec': 0.3, 'leveling.timeout_sec': 0.0}
    harness = Harness('side_imu', values, imu_mount=on_its_side)
    try:
        assert harness.bridge_up()  # timeout 0: only a leveled bridge comes up
        assert harness.node.odometry.bridge.leveled
        assert wait_for(lambda: lookup(harness, 'odom', 'base_link') is not None, 5.0)
        assert tilt_of(lookup(harness, 'odom', 'base_link')) == pytest.approx(START_TILT, abs=0.01)
    finally:
        harness.close()


def test_imu_frame_without_tf_is_not_used_unrotated(tmp_path):
    """An IMU whose header frame has no TF is ignored: with timeout 0 the bridge waits."""
    values = {'sites_dir': str(tmp_path), 'leveling.window_sec': 0.3, 'leveling.timeout_sec': 0.0}
    harness = Harness('lost_imu', values, imu_header='imu_nowhere')
    try:  # its samples would level (no mount): only dropping them keeps the bridge down
        assert not harness.bridge_up(3.0)
        ignored = harness.records.find('IMU sample ignored: no TF to its frame')
        assert ignored and ignored[0].fields['frame'] == 'imu_nowhere'
        assert ignored[0].fields['to'] == 'livox_imu_frame'
    finally:
        harness.close()


def test_imu_frame_without_tf_is_named_when_not_leveled(tmp_path):
    """After the timeout the bridge goes up unleveled and the warning names the missing frame."""
    values = {'sites_dir': str(tmp_path), 'leveling.window_sec': 0.3, 'leveling.timeout_sec': 1.0}
    harness = Harness('lost_imu_timeout', values, imu_header='imu_nowhere')
    try:
        assert harness.bridge_up()
        assert not harness.node.odometry.bridge.leveled
        warned = harness.records.find('odom not gravity-aligned')
        assert warned and 'imu_nowhere' in warned[0].fields['reason']
    finally:
        harness.close()


def test_a_tag_under_a_camera_no_parameter_names_localizes(tmp_path):
    """The camera is the TF parent of the tag frame: any camera of the robot works."""
    pose = dict(zip('xyz', TAG_IN_MAP[:3, 3].tolist()))
    quat = dict(zip(('qx', 'qy', 'qz', 'qw'), quat_from_matrix(TAG_IN_MAP)))
    tags = tmp_path / 'tags.json'
    tags.write_text(json.dumps({'base_map': {'id': 0, 'family': 'tag36h11', 'size': 0.15,
                                             **pose, **quat}}))  # fmt: skip
    overrides = {'sites_dir': str(tmp_path), 'tags_file': str(tags), 'tag.min_interval_sec': 0.0,
                 'leveling.window_sec': 0.3}  # fmt: skip
    harness = Harness('cam_b', overrides, camera='cam_b')
    try:
        assert harness.bridge_up()
        harness.robot.tag_visible = True
        assert wait_for(lambda: harness.state() == LOCALIZED, 5.0)
        assert harness.status.last.source == 'tag:base_map'
    finally:
        harness.close()
