"""The map and field layers: the lidar map of registered clouds and the mux's field view."""

from __future__ import annotations

import contextlib
import json
import time

import numpy as np
from rclpy.parameter import Parameter
from rig import PASSWORD, Rig
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty, Header, String

from dharma_bridge.core.elements import encode_json, encode_time, join_segments, parse_segment
from dharma_bridge.core.types import TypeId
from dharma_utils.ros import COMMAND, EVENTS, SENSOR, TfPublisher
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.testing import wait_for

MAP = [
    Parameter('lidar_map.topic', value='registered'),
    Parameter('lidar_map.period_sec', value=0.5),
    Parameter('lidar_map.integrate_hz', value=10.0),
    Parameter('lidar_map.voxel_m', value=0.5),
]
FIELD = {'t': 'field', 'state': 'stop', 'stop_zone': [[0.5, 0.3]], 'points': [[0.6, 0.0, 2]]}


def connect(rig: Rig, streams: dict):
    pad = rig.handheld()
    rig.send(pad.startdt())
    replies = rig.receive(until=bool)
    assert replies and pad.accept(replies[0]), 'no handshake answer'
    rig.send(pad.session_open(PASSWORD, 'pad', streams))
    welcome = rig.expect(pad, TypeId.C_SO_NA_1)
    return pad, json.loads(welcome.element)


def frames(rig: Rig, pad, kind: int, count: int = 1, timeout: float = 5.0) -> list:
    """Return the payloads of the first count whole frames of type kind."""
    parts, whole = {}, []

    def complete(asdu) -> bool:
        segment = parse_segment(asdu.element)
        got = parts.setdefault(segment.frame, {})
        got[segment.index] = segment
        if len(got) == segment.count:
            whole.append(join_segments(list(got.values())))
        return len(whole) >= count

    rig.expect(pad, kind, timeout, complete)
    return whole


def xyz(payload: bytes) -> list:
    return np.frombuffer(payload, dtype='<i2').reshape(-1, 3).tolist()


def map_frame(rig: Rig, pad, wanted: list, timeout: float = 8.0) -> list:
    """Return the first lidar map (cm rows) equal to wanted; the session kept alive meanwhile."""
    seen = []

    def match(asdu) -> bool:
        segment = parse_segment(asdu.element)
        if segment.count == 1:  # the test maps are small
            seen.append(xyz(segment.data))
        return bool(seen) and seen[-1] == wanted

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rig.send(pad.say(TypeId.C_TS_NA_1, encode_time(0)))  # keep-alive
        with contextlib.suppress(AssertionError):
            rig.expect(pad, TypeId.M_LM_NA_1, 1.0, match)
            return seen[-1]
    raise AssertionError(f'no lidar map {wanted}, saw {seen[-3:]}')


def anchor(helper, x: float):
    """Latch map -> odom (x, 0), odom -> camera_init (z 0.4) and odom -> base_link (z 0.35)."""
    moves = []
    for parent, child, at in (('map', 'odom', (x, 0, 0)), ('odom', 'camera_init', (0, 0, 0.4)),
                              ('odom', 'base_link', (0, 0, 0.35))):  # fmt: skip
        matrix = np.eye(4)
        matrix[:3, 3] = at
        moves.append((matrix, parent, child))
    TfPublisher(helper).send_static(moves)


def test_the_lidar_map_in_the_map_frame_while_wanted(ros, tmp_path):
    rig = Rig('lmap', tmp_path, MAP)
    try:
        helper = rig.helper.node
        publishing = [True]
        with rig.paused():
            anchor(helper, 10.0)
            cloud = xyz_cloud(Header(frame_id='camera_init'), [[2.1, 1.1, 0.2], [2.2, 1.2, 0.3],
                                                              [5.0, 0.0, -0.3]])  # fmt: skip
            pub = helper.create_publisher(PointCloud2, 'registered', SENSOR)
            helper.create_timer(0.05, lambda: publishing[0] and pub.publish(cloud))
            restarted = helper.create_publisher(Empty, 'odometry/restarted', EVENTS)
        topic = f'{rig.ns}/registered'
        pad, welcome = connect(rig, {'map': True})
        assert welcome['layers'] == ['lidar', 'map', 'field']
        assert wait_for(lambda: helper.count_subscribers(topic) == 1, 3.0)
        # one voxel of 0.5 m: odom z 0.6 and 0.7 (the floor at 0); odom z 0.1 is the floor
        map_frame(rig, pad, [[1225, 125, 75]])
        state = rig.state(pad, lambda s: s['layers']['map']['state'] == 'ok')
        assert state['layers']['map'] == {'state': 'ok', 'points': 1, 'voxel': 0.5}
        assert state['layers']['lidar'] == {'state': 'off'}
        with rig.paused():
            anchor(helper, -1.0)  # localization moved map -> odom: the map moves with it
        map_frame(rig, pad, [[125, 125, 75]])
        publishing[0] = False
        restarted.publish(Empty())
        map_frame(rig, pad, [])  # cleared: an empty map
        rig.send(pad.say(TypeId.C_SS_NA_1, encode_json({'map': False})))
        assert wait_for(lambda: helper.count_subscribers(topic) == 0, 3.0)
        state = rig.state(pad, lambda s: s['layers']['map']['state'] == 'off')
        assert state['layers']['map']['points'] == 0
    finally:
        rig.close()


def test_the_field_view_is_forwarded_while_wanted(ros, tmp_path):
    rig = Rig('lfield', tmp_path)
    try:
        helper = rig.helper.node
        with rig.paused():
            pub = helper.create_publisher(String, 'control/field_view', COMMAND)
            text = json.dumps(FIELD)
            helper.create_timer(0.1, lambda: pub.publish(String(data=text)))
        topic = f'{rig.ns}/control/field_view'
        pad, welcome = connect(rig, {})
        assert 'map' not in welcome['layers']  # no registered cloud: odometry is not fast_lio
        state = rig.state(pad)
        assert state['layers']['field'] == {'state': 'off'}
        assert state['layers']['map']['state'] == 'unavailable'
        assert helper.count_subscribers(topic) == 0
        rig.send(pad.say(TypeId.C_SS_NA_1, encode_json({'field': True})))
        assert json.loads(frames(rig, pad, TypeId.M_FV_NA_1)[0]) == FIELD
        rig.state(pad, lambda s: s['layers']['field']['state'] == 'ok')
        rig.send(pad.stop())
        assert wait_for(lambda: helper.count_subscribers(topic) == 0, 3.0)
    finally:
        rig.close()


def test_fast_lio_odometry_offers_its_registered_cloud(ros, tmp_path):
    rig = Rig('lfastlio', tmp_path, [Parameter('robot.odometry.method', value='fast_lio')])
    try:
        _, welcome = connect(rig, {'map': True})
        assert 'map' in welcome['layers']
        helper = rig.helper.node
        assert wait_for(lambda: helper.count_subscribers('/cloud_registered') == 1, 3.0)
    finally:
        rig.close()
