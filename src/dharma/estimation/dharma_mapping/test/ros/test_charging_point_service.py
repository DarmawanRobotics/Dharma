"""site/set_charging_point of site_manager_node: refusals, the file, site/status, edits."""

from __future__ import annotations

import json
import os

from test_site_manager_node import make_rig, write_site  # noqa: F401 (make_rig: a fixture)

from dharma_interfaces.msg import LocalizationStatus
from dharma_interfaces.srv import LoadSite, SetChargingPoint
from dharma_utils.testing import wait_for


def mark(rig, x=1.5, y=-0.25, yaw=1.0):
    request = SetChargingPoint.Request(x=x, y=y, yaw=yaw)
    return rig.call(SetChargingPoint, 'site/set_charging_point', request)


def test_refused_without_a_site_or_localization(make_rig):  # noqa: F811
    rig = make_rig()
    reply = mark(rig)
    assert (reply.success, reply.message) == (False, 'no site loaded: load a site first')
    write_site(rig.sites, 'lobby')
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    reply = mark(rig)
    assert (reply.success, reply.message) == (
        False, 'not localized: the charging point is a map pose')  # fmt: skip
    rig.robot.set_status(LocalizationStatus.LOCALIZED, 'tag:base_map')
    assert wait_for(lambda: rig.node.loc.localized, 3.0)
    reply = mark(rig, x=float('nan'))
    assert (reply.success, reply.message) == (False, 'x, y and yaw must be finite')
    assert not os.path.exists(os.path.join(rig.sites, 'lobby', 'charging_point.json'))


def test_marked_point_is_written_and_published(make_rig):  # noqa: F811
    rig = make_rig()
    root = write_site(rig.sites, 'lobby')
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    rig.robot.set_status(LocalizationStatus.LOCALIZED, 'tag:base_map')
    assert wait_for(lambda: rig.node.loc.localized, 3.0)
    reply = mark(rig)
    assert reply.success, reply.message
    assert reply.message == 'charging point of lobby set: x 1.500 m, y -0.250 m, yaw 57.3 deg'
    with open(os.path.join(root, 'charging_point.json'), encoding='utf-8') as f:
        data = json.load(f)
    assert (data['x'], data['y'], data['yaw'], data['frame']) == (1.5, -0.25, 1.0, 'map')
    assert wait_for(
        lambda: rig.status.last is not None and rig.status.last.has_charging_point, 3.0
    )
    last = rig.status.last
    assert (last.charging_x, last.charging_y, last.charging_yaw) == (1.5, -0.25, 1.0)
    os.remove(os.path.join(root, 'charging_point.json'))  # followed like tags.json
    assert wait_for(lambda: not rig.status.last.has_charging_point, 3.0)
    with open(os.path.join(root, 'charging_point.json'), 'w', encoding='utf-8') as f:
        f.write('{"x": 1}')
    assert wait_for(lambda: 'charging_point.json: no y, yaw' in rig.status.last.message, 3.0)
    assert mark(rig, x=2.0).success
    assert wait_for(lambda: rig.status.last.charging_x == 2.0, 3.0)
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    assert wait_for(lambda: 'routes, charging point' in rig.status.last.message, 3.0)
