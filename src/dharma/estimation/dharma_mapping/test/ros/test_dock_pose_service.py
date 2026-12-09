"""site/set_dock_pose and site/clear_dock_pose of site_manager_node: refusals, file, status."""

from __future__ import annotations

import json
import math
import os
import time

from test_site_manager_node import make_rig, write_site  # noqa: F401 (make_rig: a fixture)

from dharma_interfaces.srv import LoadSite, SetDockPose
from dharma_utils.testing import wait_for


class Records:
    """A log sink that keeps the records of the node under test."""

    def __init__(self):
        self.records = []

    def emit(self, record):
        self.records.append(record)

    def find(self, message: str) -> list:
        return [r for r in list(self.records) if r.message == message]


def set_pose(rig, site='lobby', x=0.0, y=0.0, yaw=0.0):
    request = SetDockPose.Request(site=site, x=x, y=y, yaw=yaw)
    reply = rig.call(SetDockPose, 'site/set_dock_pose', request)
    return reply.success, reply.message


def clear(rig):
    reply = rig.trigger('site/clear_dock_pose')
    return reply.success, reply.message


def load(rig, site='lobby'):
    reply = rig.call(LoadSite, 'site/load', LoadSite.Request(site=site))
    assert reply.success, reply.message
    return reply.message


def docked(rig) -> bool:
    return rig.status.last is not None and rig.status.last.has_dock_pose


def test_refused_without_a_site_for_another_site_and_when_not_finite(make_rig):  # noqa: F811
    rig = make_rig()
    assert set_pose(rig) == (False, 'no site loaded: load a site first')
    assert clear(rig) == (False, 'no site loaded: load a site first')
    root = write_site(rig.sites, 'lobby')
    load(rig)
    assert set_pose(rig, site='hall') == (
        False, 'the docked pose is for hall, the active site is lobby')  # fmt: skip
    assert set_pose(rig, site=' ') == (
        False, 'the docked pose is for no site, the active site is lobby')  # fmt: skip
    for bad in ({'x': math.nan}, {'y': math.inf}, {'yaw': -math.inf}):
        assert set_pose(rig, **bad) == (False, 'x, y and yaw must be finite')
    assert not os.path.exists(os.path.join(root, 'dock_pose.json'))
    assert clear(rig) == (False, 'lobby has no docked pose')
    assert not rig.status.last.has_dock_pose


def test_set_needs_no_localization_is_published_and_cleared_to_a_backup(make_rig):  # noqa: F811
    """Localization judges a record itself: the site manager stores what it is given."""
    rig = make_rig()
    root = write_site(rig.sites, 'lobby')
    load(rig)
    assert set_pose(rig, x=1.5, y=-0.25, yaw=1.0) == (
        True, 'docked pose of lobby set: x 1.500 m, y -0.250 m, yaw 57.3 deg')  # fmt: skip
    path = os.path.join(root, 'dock_pose.json')
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    assert (data['x'], data['y'], data['yaw'], data['frame']) == (1.5, -0.25, 1.0, 'map')
    assert wait_for(lambda: docked(rig), 3.0)
    last = rig.status.last
    assert (last.dock_x, last.dock_y, last.dock_yaw) == (1.5, -0.25, 1.0)
    assert not last.has_charging_point
    assert set_pose(rig)[0]  # a new record replaces the old one, kept as .bak
    assert wait_for(lambda: rig.status.last.dock_x == 0.0, 3.0)
    assert clear(rig) == (True, 'docked pose of lobby cleared (kept as dock_pose.json.bak)')
    assert not os.path.exists(path) and os.path.isfile(path + '.bak')
    assert wait_for(lambda: not rig.status.last.has_dock_pose, 3.0)
    assert clear(rig) == (False, 'lobby has no docked pose')


def test_edits_by_hand_show_and_their_problems_are_logged_once(make_rig):  # noqa: F811
    rig = make_rig()
    records = Records()
    rig.node.log.sinks.append(records)
    root = write_site(rig.sites, 'lobby')
    load(rig)
    path = os.path.join(root, 'dock_pose.json')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('{"x": 0.0, "y": 0.0, "yaw": 0.0, "frame": "map"}')  # seeded by hand
    assert wait_for(lambda: docked(rig), 3.0)
    assert 'routes, docked pose' in load(rig)
    os.remove(path)
    assert wait_for(lambda: not docked(rig), 3.0)
    with open(path, 'w', encoding='utf-8') as f:
        f.write('{"x": 1}')
    assert wait_for(lambda: 'dock_pose.json: no y, yaw' in rig.status.last.message, 3.0)
    assert not rig.status.last.has_dock_pose
    time.sleep(1.2)  # two more refreshes of the same broken file
    problems = records.find('site docked pose problem')
    assert len(problems) == 1 and problems[0].fields['problem'] == 'dock_pose.json: no y, yaw'
    assert set_pose(rig, x=2.0)[0]
    assert wait_for(lambda: docked(rig) and rig.status.last.dock_x == 2.0, 3.0)
    assert 'dock_pose.json' not in rig.status.last.message
