"""control/field_view: the field's zones and the points that limit it, while someone listens."""

from __future__ import annotations

import json
import time

from conftest import N, twist
from std_msgs.msg import String

from dharma_utils.ros import SENSOR_LATEST
from dharma_utils.testing import Collector, wait_for


def views(rig) -> Collector:
    return Collector(rig.helper, String, 'control/field_view', SENSOR_LATEST)


def test_nothing_is_published_until_someone_listens(make_rig):
    rig = make_rig()
    (pub,) = [p for p in rig.mux.publishers if p.topic_name == '/control/field_view']
    assert pub.get_subscription_count() == 0
    time.sleep(0.6)  # a period: the view is built only for a listener (no error either)


def test_an_obstacle_ahead_shows_in_the_zones_of_the_motion(make_rig):
    rig = make_rig()
    rig.ranges[N // 2 - 1] = rig.ranges[N // 2] = 1.0  # the two sectors around 0 deg
    seen = views(rig)
    assert wait_for(lambda: rig.mux.count_subscribers('control/field_view') > 0, 3.0)
    rig.stream(rig.nav, twist(0.5), 1.5)
    found = [json.loads(m.data) for m in seen.messages]
    moving = [v for v in found if v['heading'] == 0.0]
    assert moving, found[-1:]
    view = moving[-1]
    assert view['t'] == 'field' and view['state'] in ('limited', 'stop')
    assert view['speed'] == 0.5 and view['limited'] > view['stop'] > 0.0
    assert len(view['stop_zone']) >= 4 and len(view['limited_zone']) >= 4
    blockers = [p for p in view['points'] if p[2] > 0]
    assert blockers and all(p[0] > 0.9 and abs(p[1]) < 0.1 for p in blockers)
    # nav silent: a standing robot, its rings all around
    assert wait_for(lambda: json.loads(seen.last.data)['heading'] is None, 3.0)
