"""Localization policy: L1 (gated continuous correction), #1, #2, #3, #14."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from dharma_localization.core.config import EstimatorConfig, TagConfig
from dharma_localization.core.estimator import MapOdomEstimator, State
from dharma_localization.core.localizer import Localizer
from dharma_localization.core.sources import PoseEstimateSource
from dharma_localization.core.sources.base import Measurement
from dharma_localization.core.tags import load_site_tags, pose_values
from dharma_utils.io import SiteTag
from dharma_utils.math import Pose2D, inverse, make_transform, quat_from_rpy

BASE_CAM = make_transform((0.25, 0.0, 0.1), quat_from_rpy(-math.pi / 2, 0.0, -math.pi / 2))
MAP_TAG = make_transform((2.5, 0.3, 0.4), quat_from_rpy(-math.pi / 2, 0.0, math.pi / 2))
FIX = np.diag([0.02**2, 0.02**2, math.radians(1.0) ** 2])


def localizer(**tag):
    loc = Localizer(MapOdomEstimator(EstimatorConfig()), TagConfig(min_interval_sec=0.0, **tag))
    loc.set_tags({'base_map': SiteTag('base_map', 0, 'tag36h11', 0.15, pose=pose_values(MAP_TAG))})
    return loc


def cam_tag_seen_from(map_base: Pose2D) -> np.ndarray:
    return inverse(map_base.to_matrix() @ BASE_CAM) @ MAP_TAG


def test_tag_in_view_localizes_then_corrects_through_the_gate():
    loc = localizer()
    truth_map_odom = Pose2D(1.0, -1.0, 0.6)
    robot = Pose2D(0.2, 0.1, 0.15)  # the tag 2.3 m ahead, slightly to the left
    odom = truth_map_odom.inverse() @ robot
    loc.track(odom, 1.0)
    m = loc.measure_tag('base_map', BASE_CAM, cam_tag_seen_from(robot), 1.0)
    assert isinstance(m, Measurement), m
    samples = loc.on_tag(m, odom, 1.0)
    assert samples and loc.estimator.state is State.LOCALIZED
    assert loc.estimator.map_odom.to_array() == pytest.approx(truth_map_odom.to_array())
    # a small consistent drift is corrected continuously
    drifted = Pose2D(0.03, 0.0, 0.0) @ robot
    m = loc.measure_tag('base_map', BASE_CAM, cam_tag_seen_from(drifted), 2.0)
    assert loc.on_tag(m, odom, 2.0)
    # a tag that would teleport the robot 3 m is refused (detector error, wrong id)
    jump = Pose2D(3.0, 0.0, 0.0) @ robot
    m = loc.measure_tag('base_map', BASE_CAM, cam_tag_seen_from(jump), 3.0)
    before = loc.estimator.map_odom
    assert loc.on_tag(m, odom, 3.0) == []
    assert loc.estimator.map_odom == before and 'rejected' in loc.message
    assert loc.rejection == loc.message  # the gate refused this detection
    # the same detection again is skipped: it does not repeat the old rejection
    assert loc.on_tag(m, odom, 3.1) == [] and loc.rejection == ''
    assert 'rejected' in loc.message


def test_explicit_localize_takes_a_far_consistent_tag():
    """auto_correct gates; localization/start (explicit) relocalizes regardless."""
    loc = localizer()
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    far = Pose2D(0.5, -0.8, 0.4)  # consistent, but 0.9 m from where the robot is believed
    m = loc.measure_tag('base_map', BASE_CAM, cam_tag_seen_from(far), 1.0)
    assert isinstance(m, Measurement), m
    assert loc.on_tag(m, Pose2D(), 1.0) == []  # gated
    loc.localize(m, Pose2D(), 1.0)
    assert loc.estimator.base_pose().to_array() == pytest.approx(far.to_array())


def test_correction_samples_step_without_ramp():
    """#14 / T1: the old map->odom is stamped epsilon before the new one."""
    loc = localizer()
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    loc.track(Pose2D(), 0.05)
    m = Measurement(Pose2D(0.02, 0.0, 0.0), FIX, 0.06, 'pose_estimate')
    _, samples = loc.correct(m, Pose2D(), 0.06)
    (old, t_old), (new, t_new) = samples
    assert old == Pose2D() and new != Pose2D()
    assert 0.0 < t_new - t_old <= 1e-3 + 1e-12


def test_record_refused_when_not_localized_and_when_circular():
    loc = localizer()
    loc.track(Pose2D(), 0.0)
    assert 'not localized' in loc.start_record(0.0)
    m = loc.measure_tag('base_map', BASE_CAM, cam_tag_seen_from(Pose2D()), 0.0)
    loc.on_tag(m, Pose2D(), 0.0)
    assert 'circular' in loc.start_record(0.0)
    loc.reset(1.0, 'odometry restarted')
    assert 'not localized' in loc.start_record(1.0)


def test_record_session_writes_the_tag_and_survives_a_corrupt_file(tmp_path):
    """Records the tag pose seen from a yawed robot; a corrupt file gives success=false."""
    loc = localizer(record_duration_sec=1.0, record_min_samples=3)
    loc.set_tags({'base_map': SiteTag('base_map', 0, 'tag36h11', 0.15)})
    odom = Pose2D(1.0, 2.0, 0.8)
    loc.track(odom, 0.0)
    loc.localize(Measurement(Pose2D(0.2, 0.1, 0.15), FIX, 0.0, 'pose_estimate'), odom, 0.0)
    robot = loc.estimator.base_pose()
    assert loc.start_record(0.0) == ''
    assert loc.start_record(0.0) == 'already recording'
    cam_tag = cam_tag_seen_from(robot)
    for i in range(5):
        loc.record_sample('base_map', odom.to_matrix(), BASE_CAM, cam_tag, 0.1 * (i + 1))
    path = tmp_path / 'tags.json'
    path.write_text('{broken')
    ok, message = loc.finish_record(str(path))
    assert not ok and 'untouched' in message and path.read_text() == '{broken'
    assert loc.start_record(2.0) == ''
    for i in range(5):
        loc.record_sample('base_map', odom.to_matrix(), BASE_CAM, cam_tag, 3.0 + i)
    far = np.array(cam_tag)
    far[:3, 3] *= 3.0
    loc.record_sample('base_map', odom.to_matrix(), BASE_CAM, far, 9.0)  # ignored: too far
    path.write_text(json.dumps({'base_map': {'id': 0, 'family': 'tag36h11', 'size': 0.15}}))
    ok, message = loc.finish_record(str(path))
    assert ok, message
    saved = json.loads(path.read_text())['base_map']
    assert [saved[k] for k in 'xyz'] == pytest.approx([2.5, 0.3, 0.4], abs=1e-6)
    assert np.allclose(loc.tags['base_map'], MAP_TAG, atol=1e-6)


def test_record_discarded_when_localization_changes_meanwhile(tmp_path):
    loc = localizer(record_min_samples=1)
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    assert loc.start_record(0.0) == ''
    loc.record_sample('base_map', np.eye(4), BASE_CAM, cam_tag_seen_from(Pose2D()), 0.1)
    loc.reset(0.5, 'reset')
    ok, message = loc.finish_record(str(tmp_path / 't.json'))
    assert not ok and 'changed' in message


def test_no_correction_from_a_tag_being_recorded():
    loc = localizer()
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    assert loc.start_record(0.0) == ''
    m = loc.measure_tag('base_map', BASE_CAM, cam_tag_seen_from(Pose2D(0.01, 0, 0)), 0.5)
    assert loc.on_tag(m, Pose2D(), 0.5) == []


def test_status_and_uncertain_state_after_a_long_drive():
    loc = localizer()
    status = loc.status(0.0)
    assert status.state is State.NONE and math.isinf(status.sigma_xy)
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    assert loc.status(0.0).source == 'origin'
    for i in range(1, 400):
        loc.track(Pose2D(float(i), 0.0, 0.0), float(i))
    status = loc.status(400.0)
    assert status.state is State.UNCERTAIN and status.since_correction == pytest.approx(400.0)


def test_stale_odometry_makes_the_status_uncertain_and_names_it():
    loc = localizer()
    stale = 'odometry stale: nothing valid on /robot/odom for 1.2 s'
    status = loc.status(0.0, odometry=stale)
    assert status.state is State.NONE and status.message == stale
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    status = loc.status(1.0, odometry=stale)
    assert status.state is State.UNCERTAIN and status.message == stale
    assert status.source == 'origin' and math.isfinite(status.sigma_xy)
    status = loc.status(2.0)
    assert status.state is State.LOCALIZED and status.message == 'localized from origin'


def test_unknown_tag_and_missing_file():
    loc = localizer()
    assert 'not in the tags file' in loc.measure_tag('dock', BASE_CAM, np.eye(4), 0.0)
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    loc.start_record(0.0)
    ok, message = loc.finish_record('')
    assert not ok and 'no tag recorded' in message


def test_pose_estimate_is_trusted_over_the_rviz_ui_covariance():
    source = PoseEstimateSource()
    rviz = np.diag([0.25, 0.25, 0.0685])
    m = source.measure(Pose2D(1.0, 2.0, 0.5), rviz, 3.0)
    assert np.sqrt(m.covariance[0, 0]) == pytest.approx(0.05)
    tight = np.diag([1e-4, 1e-4, 1e-5])
    assert np.allclose(source.measure(Pose2D(), tight).covariance, tight)
    assert isinstance(source.measure(Pose2D(math.nan, 0.0, 0.0)), str)


def test_record_tags_records_a_frame_that_only_the_file_declares(tmp_path):
    """The frames to record are the tags the active file declares, surveyed or not."""
    path = tmp_path / 'tags.json'
    path.write_text(json.dumps({'dock_7': {'id': 7, 'family': 'tag36h11', 'size': 0.2}}))
    declared, problems = load_site_tags(str(path))
    assert problems == []
    loc = localizer(record_min_samples=3)
    loc.set_tags(declared)
    assert loc.tags == {}
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    assert loc.start_record(0.0) == ''
    assert loc.session.frames == ('dock_7',)
    for i in range(3):
        loc.record_sample('dock_7', np.eye(4), BASE_CAM, cam_tag_seen_from(Pose2D()), 0.1 * i)
    ok, message = loc.finish_record(str(path))
    assert ok, message
    saved = json.loads(path.read_text())['dock_7']
    assert saved['id'] == 7 and saved['size'] == 0.2
    assert [saved[k] for k in 'xyz'] == pytest.approx([2.5, 0.3, 0.4], abs=1e-6)
    assert loc.declared['dock_7'].size == 0.2 and np.allclose(loc.tags['dock_7'], MAP_TAG)


def test_nothing_to_record_without_declared_tags():
    loc = localizer()
    loc.set_tags({})
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    assert 'declares no tag' in loc.start_record(0.0)


def test_an_explicit_localization_keeps_its_message():
    loc = localizer()
    loc.track(Pose2D(), 0.0)
    m = Measurement(Pose2D(1.0, 0.0, 0.0), FIX, 0.0, 'dock')
    loc.localize(m, Pose2D(), 0.0)
    assert loc.message == 'localized from dock'
    loc.localize(m, Pose2D(), 1.0, 'map origin on the dock')
    assert loc.status(1.0).message == 'map origin on the dock'


def test_the_map_starts_at_the_robot_on_the_pile():
    """map->base = identity, so map->odom = inverse(odom->base), never identity."""
    loc = localizer()
    loc.track(Pose2D(), 0.0)
    odom_base = Pose2D(4.0, -2.0, 1.0)  # the odometry restarted elsewhere long ago
    epoch = loc.epoch
    samples = loc.origin_at_robot(odom_base, 2.0, 'map origin on the dock (lab: 0, 0, 0)')
    assert loc.estimator.base_pose().to_array() == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)
    assert loc.estimator.map_odom.to_array() == pytest.approx(odom_base.inverse().to_array())
    assert samples[-1][0] == loc.estimator.map_odom and loc.epoch == epoch + 1
    status = loc.status(2.0)
    assert status.source == 'dock_origin' and status.state is State.LOCALIZED  # not map = odom
    assert status.message == 'map origin on the dock (lab: 0, 0, 0)'
    assert status.sigma_xy == pytest.approx(EstimatorConfig().min_sigma_xy)


def test_carry_over_keeps_the_pose_on_the_restarted_odometry():
    loc = localizer()
    loc.track(Pose2D(3.0, 1.0, 0.5), 0.0)
    loc.localize(Measurement(Pose2D(5.0, 2.0, 1.0), FIX, 0.0, 'dock'), Pose2D(3.0, 1.0, 0.5), 0.0)
    loc.track(Pose2D(3.1, 1.0, 0.5), 0.5)
    loc.last_fused['base_map'] = 0.4
    before, sigma, epoch = loc.estimator.base_pose(), loc.estimator.sigma_xy, loc.epoch
    first = Pose2D()  # the driver restarted: its odometry starts over at the identity
    loc.track(first, 1.0)  # the jump to the new odometry, before odometry/restarted arrives
    assert loc.estimator.base_pose().distance(before) > 1.0
    message = 'pose carried over an odometry restart (gap 3.2 s): dock to re-anchor'
    m = Measurement(before, FIX * 4.0, 1.2, 'carried_over')
    (old, t_old), (new, t_new) = loc.carry_over(m, first, 1.2, message)
    assert loc.estimator.base_pose().to_array() == pytest.approx(before.to_array())
    assert new == loc.estimator.map_odom and old != new
    assert t_new == 1.2 and t_new - t_old == pytest.approx(1e-3)
    assert loc.epoch == epoch + 1 and loc.last_fused == {} and loc.motion.anchor is None
    status = loc.status(1.2)
    assert status.source == 'carried_over' and status.message == message
    assert status.sigma_xy == pytest.approx(2.0 * 0.02) and status.sigma_xy > sigma
    cov = loc.estimator.covariance.copy()
    loc.track(Pose2D(0.04, 0.0, 0.0), 1.3)  # the new odometry moves on: no jump counted
    assert np.array_equal(loc.estimator.covariance, cov)
    assert loc.estimator.base_pose().distance(before) == pytest.approx(0.04)


def test_record_one_frame_waits_for_it_and_leaves_the_others(tmp_path):
    """record_tag: that tag alone, its window from its first detection; others are refused."""
    path = tmp_path / 'tags.json'
    declared = {'tag36h11:5': {'name': 'Door', 'id': 5, 'family': 'tag36h11', 'size': 0.16}}
    path.write_text(json.dumps({**declared, 'other': {'id': 7, 'family': 'tag36h11'}}))
    loc = localizer(record_min_samples=3, record_wait_sec=5.0, record_duration_sec=1.0)
    loc.set_tags(load_site_tags(str(path))[0])
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    assert loc.start_record(0.0, 'nope') == 'nope is not declared in the tags file'
    assert loc.start_record(0.0, 'tag36h11:5') == ''
    assert loc.session.frames == ('tag36h11:5',) and loc.session.end_time == 5.0
    seen = cam_tag_seen_from(Pose2D())
    loc.record_sample('other', np.eye(4), BASE_CAM, seen, 1.0)  # not this recording's
    for i in range(3):
        loc.record_sample('tag36h11:5', np.eye(4), BASE_CAM, seen, 3.0 + 0.1 * i)
    assert loc.session.end_time == 4.0
    ok, message = loc.finish_record(str(path))
    assert ok, message
    saved = json.loads(path.read_text())
    assert saved['tag36h11:5']['name'] == 'Door' and 'x' not in saved['other']
    assert loc.recorded['tag36h11:5'].samples == 3
    assert loc.start_record(5.0, 'tag36h11:5') == ''
    ok, message = loc.finish_record(str(path))  # nothing came within the wait
    assert (ok, message) == (False, 'tag36h11:5 not in view closer than 4 m within 5 s')
    assert loc.recorded == {} and 'x' in json.loads(path.read_text())['tag36h11:5']


def test_a_surveyed_tag_is_surveyed_anew_once_its_pose_is_cleared_and_localized_again():
    """Its own correction makes it circular; cleared (replace), it no longer corrects."""
    loc = localizer(record_min_samples=3)
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    seen = cam_tag_seen_from(Pose2D())
    loc.on_tag(loc.measure_tag('base_map', BASE_CAM, seen, 1.0), Pose2D(), 1.0)
    assert loc.start_record(1.0, 'base_map').startswith('circular: ')
    loc.set_tags({'base_map': SiteTag('base_map', 0, 'tag36h11', 0.15)})  # survey cleared
    assert loc.start_record(1.0, 'base_map').startswith('circular: ')  # still in map->odom
    loc.assume_origin(2.0)  # localized again without it (dock, pose estimate, another tag)
    assert loc.measure_tag('base_map', BASE_CAM, seen, 3.0) == 'base_map is not in the tags file'
    assert loc.start_record(3.0, 'base_map', wait=2.0) == ''
    assert loc.session.end_time == 5.0  # the caller's wait, shorter than record_wait_sec


@pytest.mark.parametrize('change', ['delete', 'move'])
def test_a_tag_deleted_or_moved_while_recorded_gets_no_pose(tmp_path, change):
    """site/delete_tag or an id change during record_tag: no undeclared pose-only entry."""
    path = tmp_path / 'tags.json'
    door = {'name': 'Door', 'id': 5, 'family': 'tag36h11', 'size': 0.16}
    path.write_text(json.dumps({'tag36h11:5': door}))
    loc = localizer(record_min_samples=3, record_wait_sec=5.0, record_duration_sec=1.0)
    loc.set_tags(load_site_tags(str(path))[0])
    loc.track(Pose2D(), 0.0)
    loc.assume_origin(0.0)
    assert loc.start_record(0.0, 'tag36h11:5') == ''
    after = {} if change == 'delete' else {'tag36h11:6': {**door, 'id': 6}}
    path.write_text(json.dumps(after))  # the site manager, called by another client
    for i in range(3):
        loc.record_sample('tag36h11:5', np.eye(4), BASE_CAM, cam_tag_seen_from(Pose2D()), 1 + i)
    ok, message = loc.finish_record(str(path))
    assert (ok, message) == (
        False,
        'tag36h11:5 not saved: deleted or changed in the tags file meanwhile',
    )
    assert json.loads(path.read_text()) == after and loc.recorded == {}
