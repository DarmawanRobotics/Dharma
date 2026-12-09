"""The pile and the sites: a new site starts on it, one with a frame of its own never does."""

from __future__ import annotations

import pytest

rclpy = pytest.importorskip('rclpy')

from dock_rig import DOCKED, ODOM, Rig, restart_odometry, rigs, stays  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_localization.core.dock_plan import framed  # noqa: E402
from dharma_utils.math import Pose2D  # noqa: E402
from dharma_utils.testing import wait_for  # noqa: E402

HELD = {'has_map': True, 'routes': 1}  # mapped from its start point, a route taught
FRAMED = framed('lab', 'a map, 1 route')
NOT_YET = 'docked pose not recorded yet'
NONE = LocalizationStatus.NONE


@pytest.fixture
def rig(request, tmp_path):
    """Start rigs for this test."""
    with rigs(request.node.name, tmp_path) as make:
        yield make


def record(r: Rig) -> tuple:
    reply = r.trigger('/localization/record_dock_pose')
    return reply.success, reply.message


def unlocalized(r: Rig) -> bool:
    """Return True while the robot is NONE: neither the pile nor map = odom, nothing recorded."""
    return r.source() == '' and r.base() is None and not r.site.requests


def test_not_charging_without_a_docked_pose_takes_the_start_point(rig):
    r = rig(word='idle', held=HELD)
    assert r.wait_source('origin') and r.at(ODOM)  # map = odom, as without dock.enabled
    assert stays(lambda: not r.site.requests and r.source() == 'origin', 1.5)
    assert not r.records.find('dock: resting on the pile')


def test_charging_at_a_site_with_a_docked_pose_localizes_on_the_pile(rig):
    r = rig(pose=DOCKED, held=HELD)
    assert r.wait_source('dock') and r.at(DOCKED)
    assert r.records.find('dock: resting on the pile') and r.site.requests == []


def test_charging_at_a_site_with_a_frame_but_no_docked_pose_leaves_it_none(rig):
    """d3pqnkantor: a map and a route from its start point, Dharma restarted on a pile."""
    r = rig(held=HELD)
    assert wait_for(lambda: r.message() == FRAMED, 5.0)
    assert r.status.last.state == NONE and stays(lambda: unlocalized(r), 1.5)
    assert len(r.records.find(FRAMED)) == 1 and not r.records.find('dock_origin')
    assert record(r) == (False, 'not localized')
    r.driver.say('idle')
    assert wait_for(lambda: r.node.dock.pile.episode is None, 3.0)
    r.driver.move(0.3)
    r.driver.say('charging')  # a later rest: still not localized, nothing recorded
    assert wait_for(lambda: r.node.dock.pile.settled, 3.0) and stays(lambda: unlocalized(r), 1.0)
    estimate = Pose2D(4.0, 1.5, 0.2)
    r.estimate(estimate)  # the operator says where the pile is in the site's frame
    assert wait_for(lambda: r.site.requests, 3.0)
    assert Pose2D(*r.site.requests[0][1:]).distance(estimate) < 1e-6


def test_odometry_started_on_the_pile_is_no_start_point_either(rig):
    """S10: FAST-LIO starts with the stack, on the pile: map = odom there is the pile as origin."""
    r = rig(word='', held=HELD, dock__start_wait_sec=3.0)
    assert wait_for(lambda: r.node.dock.pending is not None, 3.0)
    restart_odometry(r)  # odom->base over at the identity, on the pile
    r.driver.say('charging')
    assert wait_for(lambda: r.message() == FRAMED, 4.0)
    assert stays(lambda: unlocalized(r) and r.node.dock.pending is None, 1.0)


def test_assume_origin_says_map_equal_odom_is_the_sites_frame(rig):
    r = rig(held=HELD)
    assert wait_for(lambda: r.message() == FRAMED, 5.0)
    assert r.trigger('/localization/assume_origin').success
    assert wait_for(lambda: r.site.requests, 3.0)  # recorded in this stay, in map = odom
    assert Pose2D(*r.site.requests[0][1:]).distance(ODOM) < 1e-6


def test_charging_at_a_new_site_still_starts_the_map_on_the_pile(rig):
    r = rig(held={'has_map': False, 'routes': 0})
    assert wait_for(lambda: r.site.requests, 5.0)
    assert r.site.requests == [('lab', 0.0, 0.0, 0.0)] and r.source() == 'dock_origin'


def test_a_new_sites_origin_waits_for_the_site_manager_to_serve(rig):
    """site/set_dock_pose not there yet at the start: 0, 0, 0 is asked for again, not lost."""
    r = rig(serve=False)
    assert r.wait_source('dock_origin') and r.at(Pose2D())
    assert wait_for(lambda: r.records.find(NOT_YET), 3.0)
    assert stays(lambda: len(r.records.find(NOT_YET)) == 1, 1.0)  # asked again, said every 5 s
    r.site.serve()
    assert wait_for(lambda: r.site.requests, 5.0) and len(r.site.requests) == 1
    assert Pose2D(*r.site.requests[0][1:]).distance(Pose2D()) < 1e-6
