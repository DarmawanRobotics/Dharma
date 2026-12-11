"""The mux with field.static_enabled: safety_moving with each scan splits the obstacles."""

from __future__ import annotations

import json
import math
import time

from conftest import N, twist
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import pytest
from std_msgs.msg import String

from dharma_interfaces.msg import SectorScan
from dharma_utils.ros import SENSOR_LATEST
from dharma_utils.testing import Collector, wait_for

STATIC = {
    'field.static_enabled': True,
    'field.static_margin': 0.03,
    'field.static_lateral_margin': 0.02,
    'field.static_min_gap': 0.02,
}
# sectors centred at +-32.5 deg, 0.633 m out: 0.13 m ahead of the default body's front edge and
# 0.06 m beside its side (in the 0.10 m moving lane, outside the 0.02 m static one)
POSTS = (42, 29)
POST_RANGE = 0.633
NAME = 'control_mux: static obstacles'


def pair_publisher(rig) -> dict:
    """Publish each safety scan with its safety_moving (same header) at 10 Hz, not the rig."""
    pub = rig.helper.create_publisher(SectorScan, 'perception/safety_moving', 10)
    state = {'moving': True, 'static': set(POSTS)}  # send safety_moving; its static sectors

    def message(ranges) -> SectorScan:
        msg = SectorScan()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = stamp
        msg.angle_min, msg.angle_increment, msg.range_max = -math.pi, 2 * math.pi / N, 4.0
        msg.ranges = [float(r) for r in ranges]
        return msg

    def publish():
        nonlocal stamp
        stamp = rig.helper.get_clock().now().to_msg()
        rig.scan_pub.publish(message(rig.ranges))
        if state['moving']:
            moving = [4.0 if i in state['static'] else r for i, r in enumerate(rig.ranges)]
            pub.publish(message(moving))

    stamp = None
    rig.scanning = False
    rig.helper.create_timer(0.1, publish)
    assert wait_for(lambda: pub.get_subscription_count() > 0, 5.0)
    return state


def forward(rig, vx: float = 0.5, seconds: float = 0.8) -> list[float]:
    start = len(rig.out.messages)
    rig.stream(rig.nav, twist(vx), seconds)
    time.sleep(0.05)
    return [m.linear.x for m in rig.outputs_since(start)]


def newest_view(seen) -> dict:
    return json.loads(seen.last.data)


def level(diagnostics):
    for msg in reversed(diagnostics.messages):
        for status in msg.status:
            if status.name.endswith(NAME):
                return status.level
    return None


@pytest.fixture
def rig(make_rig):
    rig = make_rig(**STATIC)
    for i in POSTS:
        rig.ranges[i] = POST_RANGE
    return rig


def test_static_posts_beside_the_lane_let_the_robot_pass_at_the_capped_speed(rig):
    diagnostics = Collector(rig.helper, DiagnosticArray, 'diagnostics', 10)
    seen = Collector(rig.helper, String, 'control/field_view', SENSOR_LATEST)
    state = pair_publisher(rig)
    assert wait_for(lambda: rig.mux.count_subscribers('control/field_view') > 0, 3.0)
    assert wait_for(lambda: level(diagnostics) == DiagnosticStatus.OK, 3.0)

    passing = forward(rig)[-8:]
    assert passing and sum(v == pytest.approx(0.3) for v in passing) >= len(passing) // 2
    assert max(passing) <= 0.3 + 1e-6  # static_slow_speed: a post 0.15 m from the body
    assert wait_for(lambda: 'static' in newest_view(seen), 2.0)
    view = newest_view(seen)
    assert len(view['static']) == len(view['points']) == 2 and all(view['static'])

    state['static'] = set()  # the same posts moving: today's field stops the robot
    time.sleep(0.25)
    assert forward(rig)[-8:] == [0.0] * 8
    assert wait_for(lambda: newest_view(seen).get('static') == [False, False], 2.0)

    state['moving'] = False  # no safety_moving: every obstacle moving, the view has no 'static'
    time.sleep(0.25)
    assert forward(rig)[-8:] == [0.0] * 8
    assert wait_for(lambda: 'static' not in newest_view(seen), 2.0)
    assert wait_for(lambda: level(diagnostics) == DiagnosticStatus.WARN, 3.0)


def test_without_the_feature_safety_moving_is_not_read(make_rig):
    rig = make_rig()
    for i in POSTS:
        rig.ranges[i] = POST_RANGE
    pub = rig.helper.create_publisher(SectorScan, 'perception/safety_moving', 10)
    time.sleep(0.3)
    assert pub.get_subscription_count() == 0
    assert forward(rig)[-8:] == [0.0] * 8  # the posts in the moving lane stop the robot
