"""Localization on the charging pile (dock.enabled): start, settle, fix, refuse, record."""

from __future__ import annotations

import math
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from dock_rig import DOCKED, ODOM, Rig, rigs  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_interfaces.srv import LoadFile  # noqa: E402
from dharma_localization.core.carry import RESTART_ERROR  # noqa: E402
from dharma_localization.core.dock_plan import RESTARTED_START, not_docked  # noqa: E402
from dharma_localization.utils.dock_input import dock_input  # noqa: E402
from dharma_utils.math import Pose2D  # noqa: E402
from dharma_utils.testing import wait_for  # noqa: E402

NONE = LocalizationStatus.NONE


@pytest.fixture
def rig(request, tmp_path):
    """Start rigs for this test."""
    with rigs(request.node.name, tmp_path) as make:
        yield make


def stays(condition, seconds: float) -> bool:
    """Return True when condition holds for the whole time."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if not condition():
            return False
        time.sleep(0.02)
    return True


def leave_and_return(r: Rig, dx: float = 0.0):
    """Undock, drive with dx of odometry drift, dock again."""
    r.driver.say('idle')
    assert wait_for(lambda: r.node.dock.pile.episode is None, 3.0)  # the stay ended
    r.driver.move(dx)
    r.driver.say('charging')


def test_off_by_default_and_without_a_topic(tmp_path):
    """dock.enabled false: no charge_state, site/status or record_dock_pose; empty topic: off."""
    r = Rig(tmp_path, 'dock_off', dock__enabled=False)
    try:
        assert r.wait_source('origin')  # assume_start_origin as before
        assert r.node.dock is None and r.probe.count_subscribers('/robot/charge_state') == 0
        assert r.probe.count_subscribers('/site/status') == 0
        assert '/localization/record_dock_pose' not in dict(r.node.get_service_names_and_types())
    finally:
        r.close()
    r = Rig(tmp_path, 'dock_no_topic', dock__charge_state_topic=' ')
    try:
        assert r.node.dock is None and r.wait_source('origin')
        assert r.probe.count_subscribers('/site/status') == 0
        assert dock_input(r.node, None) is None  # logged at start, before the records sink
        assert r.records.find('dock localization off: dock.charge_state_topic is empty')
    finally:
        r.close()


def test_started_on_the_pile_with_a_docked_pose_takes_it(rig):
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    assert r.at(DOCKED) and r.node.localizer.estimator.map_odom.distance(Pose2D()) > 0.5
    assert wait_for(lambda: r.message() == 'localized from dock', 3.0)
    (event,) = r.records.find('dock_localized')
    assert event.fields['site'] == 'lab' and event.fields['was'] == 'none'
    assert r.site.requests == []


def test_started_on_the_pile_without_one_the_map_starts_there(rig):
    r = rig()
    assert wait_for(lambda: r.site.requests, 5.0)
    assert r.site.requests == [('lab', 0.0, 0.0, 0.0)] and r.source() == 'dock_origin'
    assert r.at(Pose2D())  # map->base = identity: map->odom = inverse(odom->base)
    origin = 'map origin on the dock (lab had no docked pose: recording 0, 0, 0)'
    assert wait_for(lambda: r.message() == origin, 3.0)
    r.driver.move(0.05)  # a nudge: a second window settles, nothing more is recorded
    assert stays(lambda: len(r.site.requests) == 1, 1.5)
    r.site.publish('lab', Pose2D())  # site_manager stored it: the next stay takes it
    assert r.wait_source('dock') and r.at(Pose2D())


def test_started_away_from_the_pile_stays_none_until_it_docks(rig):
    r = rig(word='idle', pose=DOCKED)
    assert wait_for(lambda: r.message() == not_docked('lab'), 5.0)
    assert r.status.last.state == NONE and len(r.records.find(not_docked('lab'))) == 1
    assert stays(lambda: r.source() == '' and not r.site.requests, 1.0)
    r.driver.say('charging')
    assert r.wait_source('dock') and r.at(DOCKED)


def test_started_away_from_the_pile_without_a_docked_pose_map_is_odom(rig):
    r = rig(word='idle')
    assert r.wait_source('origin')
    map_odom = r.node.localizer.estimator.map_odom
    assert map_odom.distance(Pose2D()) < 1e-9 and abs(map_odom.yaw) < 1e-9 and r.at(ODOM)
    assert r.site.requests == []


def test_a_settle_slower_than_the_deadline_still_starts_the_map_on_the_pile(rig):
    """Charging on the pile: the deadline never makes map = odom there (stalls, a slow settle)."""
    r = rig(dock__start_wait_sec=1.0, dock__settle_sec=2.0)
    assert stays(lambda: r.source() == '', 1.5)
    assert wait_for(lambda: r.site.requests, 3.0) and r.at(Pose2D())
    assert r.site.requests == [('lab', 0.0, 0.0, 0.0)]


def test_started_while_docking_waits_for_the_pile(rig):
    r = rig(word='docking', dock__start_wait_sec=1.0)
    docking = 'starting: charge_state is docking: waiting for charging (on the dock) or idle'
    assert wait_for(lambda: r.message() == docking, 3.0)
    assert stays(lambda: r.source() == '', 1.5)  # past the deadline: no map = odom
    r.driver.say('charging')
    assert wait_for(lambda: r.site.requests, 3.0) and r.at(Pose2D())


def restart_odometry(r: Rig):
    """The driver restarts: a silence, the odometry over at the identity, odometry/restarted."""
    r.driver.silent = True
    time.sleep(0.6)
    r.driver.restart()
    time.sleep(0.1)
    r.restarts.publish(Empty())
    assert wait_for(lambda: r.records.find(RESTART_ERROR), 3.0)


def test_an_odometry_restart_before_the_start_decides_takes_no_map_equal_odom(rig):
    r = rig(word='', dock__start_wait_sec=2.0)  # no charge_state yet
    waiting = 'starting: waiting for charge_state on /robot/charge_state'
    assert wait_for(lambda: r.message() == waiting, 3.0)
    restart_odometry(r)
    assert wait_for(lambda: r.message() == RESTARTED_START, 4.0)
    assert stays(lambda: r.source() == '' and r.node.dock.pending is None, 1.0)


def test_after_a_restart_the_start_still_takes_the_pile(rig):
    r = rig(word='', dock__start_wait_sec=3.0)
    assert wait_for(lambda: r.node.dock.pending is not None, 3.0)
    restart_odometry(r)
    r.driver.say('charging')  # the pile is physical: the new odometry is fine for it
    assert wait_for(lambda: r.site.requests, 3.0) and r.at(Pose2D())


def test_charging_by_cable_is_away_from_the_pile(rig):
    """line_charging (s10_ros2 with Charge 6 of its own): decided at once, nothing recorded."""
    r = rig(word='line_charging')
    assert r.wait_source('origin') and r.at(ODOM)  # map = odom, as off the pile
    assert stays(lambda: not r.site.requests, 1.0)
    assert not r.records.find('charge_state not in the Driver Contract')
    reply = r.trigger('/localization/record_dock_pose')
    assert not reply.success and reply.message == 'not on the dock: charge_state is line_charging'


def test_started_without_site_status_waits(rig):
    r = rig(site=None, dock__start_wait_sec=1.0)
    waiting = 'starting: waiting for site/status (site_manager_node)'
    assert wait_for(lambda: r.message() == waiting, 5.0)
    assert stays(lambda: r.source() == '' and r.message() == waiting, 2.0)  # no deadline


def test_moving_or_stale_odometry_is_not_resting(rig):
    r = rig(word='idle', pose=DOCKED)
    assert wait_for(lambda: r.message() == not_docked('lab'), 5.0)
    r.driver.speed = 0.2
    r.driver.say('charging')
    assert stays(lambda: r.source() == '', 1.5)  # charging while moving: never still
    r.driver.speed = 0.0
    assert r.wait_source('dock')
    r.driver.silent = True
    assert wait_for(lambda: 'odometry stale' in r.message(), 3.0)
    assert wait_for(lambda: r.records.find('dock: left the pile'), 3.0)
    assert 'odometry stale' in r.records.find('dock: left the pile')[0].fields['reason']


def test_other_words_and_a_dead_publisher_neither_fix_nor_record(rig):
    r = rig(word='idle')
    assert r.wait_source('origin')
    for pose in (None, DOCKED):  # no docked pose: no record; a docked pose: no fix
        r.site.publish('lab', pose)
        for word in ('error', 'docking', 'undocking', 'full'):
            r.driver.say(word)
            assert stays(lambda: r.source() == 'origin' and not r.site.requests, 0.7), word
    r.driver.speed = 0.2  # moving: no window settles while the publisher goes away
    r.driver.say('charging')
    assert wait_for(lambda: r.node.dock.word == 'charging', 3.0)
    r.driver.destroy_publisher(r.driver.words)
    time.sleep(1.5)  # the publisher is counted again within a second
    r.driver.speed = 0.0
    assert stays(lambda: r.source() == 'origin', 2.0)  # 'charging' cached, nobody behind it


def test_the_first_rest_records_once_and_the_record_then_localizes(rig):
    r = rig(word='idle')
    assert r.wait_source('origin')
    r.driver.say('charging')
    assert wait_for(lambda: r.site.requests, 5.0)
    site, x, y, yaw = r.site.requests[0]
    assert site == 'lab' and Pose2D(x, y, yaw).distance(ODOM) < 1e-6  # map = odom
    assert wait_for(lambda: r.records.find('dock_pose_recorded'), 3.0)
    assert r.records.find('dock_pose_recorded')[0].fields['how'] == 'auto'
    r.driver.move(0.05)
    assert stays(lambda: len(r.site.requests) == 1, 1.5)  # the second window records nothing
    r.site.publish('lab', Pose2D(x, y, yaw))
    assert r.wait_source('dock') and r.at(Pose2D(x, y, yaw))


def test_a_drifted_return_is_re_anchored_with_a_warning_when_large(rig):
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    leave_and_return(r, 0.4)
    assert wait_for(lambda: r.records.find('dock: large correction'), 5.0)
    assert r.records.find('dock: large correction')[0].fields['correction_m'] == pytest.approx(0.4)
    assert wait_for(lambda: r.at(DOCKED), 3.0)
    before = len(r.records.find('dock: localized on the pile'))
    leave_and_return(r, 0.02)
    assert wait_for(lambda: len(r.records.find('dock: localized on the pile')) > before, 5.0)
    info = r.records.find('dock: localized on the pile')[-1]
    assert info.fields['correction_m'] == pytest.approx(0.02)
    assert len(r.records.find('dock: large correction')) == 1 and r.at(DOCKED, 1e-6)


def test_a_far_dock_is_refused_until_a_reset(rig):
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    leave_and_return(r, 5.0)
    assert wait_for(lambda: r.message().startswith('resting on a dock 5.00 m / 0.0 deg'), 5.0)
    (error,) = r.records.find('dock: correction refused')
    assert error.fields['limit_m'] == 3.0 and r.base().distance(DOCKED) == pytest.approx(5.0)
    assert 'reset to localize on the dock' in r.message()
    assert r.trigger('/localization/reset').success
    assert wait_for(lambda: r.at(DOCKED) and r.source() == 'dock', 5.0)


def test_a_refusal_leaves_the_status_with_its_stay(rig):
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    leave_and_return(r, 5.0)
    assert wait_for(lambda: r.message().startswith('resting on a dock 5.00 m'), 5.0)
    r.driver.say('idle')  # off the pile: the refusal no longer describes the robot
    assert wait_for(lambda: r.message() == 'localized from dock', 3.0)
    assert r.source() == 'dock' and r.base().distance(DOCKED) == pytest.approx(5.0)


def test_only_the_site_of_the_tags_file_applies(rig, tmp_path):
    hall = Pose2D(3.0, 2.0, 0.5)
    r = rig(pose=DOCKED, dock__settle_sec=1.0)
    assert r.wait_source('dock')
    r.site.publish('hall', hall)  # site_manager switched, the tags file is still lab's
    assert stays(lambda: r.at(DOCKED), 2.5)
    path = str(tmp_path / 'hall' / 'tags.json')
    reply = r.spinner.call(r.probe.create_client(LoadFile, '/localization/load_tags'),
                           LoadFile.Request(path=path, create=False))  # fmt: skip
    assert reply.success, reply.message
    assert wait_for(lambda: len(r.records.find('dock_localized')) == 2, 5.0) and r.at(hall)
    assert [e.fields['site'] for e in r.records.find('dock_localized')] == ['lab', 'hall']


def test_record_dock_pose_refuses_then_records_a_pose_estimate(rig):
    r = rig(word='idle', pose=DOCKED, dock__settle_sec=2.0)
    assert wait_for(lambda: r.message() == not_docked('lab'), 5.0)

    def record():
        reply = r.trigger('/localization/record_dock_pose')
        return reply.success, reply.message

    assert record() == (False, 'not on the dock: charge_state is idle')
    r.driver.say('charging')
    assert wait_for(lambda: r.node.dock.word == 'charging', 3.0)
    refused, message = record()
    assert not refused and message.startswith('settling on the dock: '), message
    assert r.wait_source('dock')
    assert record() == (False, 'localized from the docked pose itself: '
                               'set a pose estimate or show a tag first')  # fmt: skip
    estimate = Pose2D(2.1, 1.0, 0.4)
    r.estimate(estimate)
    assert r.wait_source('pose_estimate')
    assert record() == (True, 'docked pose of lab set')
    (request,) = r.site.requests
    assert Pose2D(*request[1:]).distance(estimate) < 1e-6
    assert r.records.find('dock_pose_recorded')[0].fields['how'] == 'service'


def test_a_pose_estimate_on_the_pile_holds_until_it_docks_again(rig):
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    estimate = Pose2D(2.3, 1.0, 0.4 + math.radians(2.0))
    r.estimate(estimate)
    assert r.wait_source('pose_estimate')
    r.driver.move(0.05)  # a nudge on the pile: another window, no snap back
    assert stays(lambda: r.source() == 'pose_estimate', 1.5)
    leave_and_return(r)
    assert r.wait_source('dock') and r.base().distance(DOCKED) < 0.06


def test_a_short_stall_on_the_pile_keeps_the_stay_and_a_pose_estimate(rig):
    """A late odometry message (0.4 s) is no departure: the operator's estimate holds."""
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    estimate = Pose2D(2.4, 1.0, 0.4)  # the docked pose is 0.4 m off: the operator corrects it
    r.estimate(estimate)
    assert r.wait_source('pose_estimate')
    r.driver.silent = True
    time.sleep(0.4)
    r.driver.silent = False
    assert stays(lambda: r.source() == 'pose_estimate', 1.5)  # settle_sec 0.5: no snap back
    assert not r.records.find('dock: left the pile') and r.at(estimate, 1e-3)
    reply = r.trigger('/localization/record_dock_pose')
    assert reply.success, reply.message


SKIPPED = 'dock: the docked pose is not recorded: set a pose estimate on the pile'


def test_a_cleared_docked_pose_is_not_recorded_again(rig):
    """Cleared as wrong: the robot still localized from it must not write it back."""
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    r.site.publish('lab', None)  # site/clear_dock_pose
    leave_and_return(r)
    assert wait_for(lambda: r.records.find(SKIPPED), 5.0)
    assert r.records.find(SKIPPED)[0].fields['reason'] == 'localized from the docked pose itself'
    assert stays(lambda: not r.site.requests, 1.0)
    estimate = Pose2D(2.2, 1.0, 0.4)
    r.estimate(estimate)  # the operator's estimate on the pile: recorded in this stay
    assert wait_for(lambda: r.site.requests, 3.0)
    assert Pose2D(*r.site.requests[0][1:]).distance(estimate) < 1e-6


def test_a_loose_estimate_is_not_recorded(rig):
    r = rig(word='idle', dock__record_max_sigma_xy=0.005)  # below the estimator's floor
    assert r.wait_source('origin')
    r.driver.say('charging')
    assert wait_for(lambda: r.records.find(SKIPPED), 5.0)
    assert r.records.find(SKIPPED)[0].fields['reason'].startswith('sigma 0.01 m')
    assert stays(lambda: not r.site.requests and len(r.records.find(SKIPPED)) == 1, 1.0)
