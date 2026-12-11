"""The side-camera node for the app: status mapping, stale status, the layer's points and near."""

from __future__ import annotations

import json

import numpy as np
import pytest

from dharma_bridge.core.lidar import Cloud, CloudError
from dharma_bridge.core.side_camera import (
    MAX_POINTS,
    StatusKeeper,
    layer_json,
    layer_payload,
    obstacles,
    status_view,
)
from dharma_bridge.core.state import Snapshot, state_json
from dharma_bridge.core.streams import Wants, selection
from dharma_bridge.utils.side_camera import SideCameraLayer, SideCameraStatus

FLOAT32 = 7
FIELDS = {'x': (0, FLOAT32), 'y': (4, FLOAT32), 'z': (8, FLOAT32), 'near': (12, FLOAT32)}


def status(state='ok', left=3.0, right=2.96, left_obstacles=3, right_obstacles=1) -> str:
    """Return a status as sidecam_node publishes it (the keys the bridge reads, and others)."""
    cameras = {
        'left': {'up': True, 'fps': left, 'obstacles': left_obstacles, 'near_blocked': 1},
        'right': {'up': True, 'fps': right, 'obstacles': right_obstacles, 'near_blocked': 0},
    }
    body = {'state': state, 'enabled': True, 'shadow': True, 'cameras': cameras, 'cpu_pct': 40.1}
    return json.dumps(body, separators=(',', ':'))


def cloud(rows, fields=FIELDS) -> Cloud:
    data = np.asarray(rows, dtype='<f4').reshape(-1, 4).tobytes()
    return Cloud(data, len(rows), 1, 16, 16 * len(rows), dict(fields))


def test_a_status_maps_to_state_fps_obstacles_and_mode():
    assert status_view(status()) == {
        'state': 'ok',
        'fps': [3.0, 3.0],
        'obstacles': 4,
        'mode': 'shadow',
    }
    for word in ('degraded', 'down', 'off', 'learning'):
        assert status_view(status(word))['state'] == word


@pytest.mark.parametrize(
    'text',
    ['', 'not json', '[1, 2]', '{"state": 3}', '{"state": "broken"}', '{"cameras": {}}', '"ok"'],
)
def test_a_malformed_status_is_none(text):
    assert status_view(text) is None


def test_missing_or_broken_camera_figures_count_as_zero():
    cameras = {'left': {'fps': 'fast', 'obstacles': -2}, 'right': 'down', 'rear': {'obstacles': 2}}
    odd = {'state': 'degraded', 'cameras': cameras}
    assert status_view(json.dumps(odd)) == {
        'state': 'degraded',
        'fps': [0.0, 0.0],
        'obstacles': 2,
        'mode': 'shadow',
    }
    bare = status_view('{"state": "down"}')
    assert bare == {'state': 'down', 'fps': [0.0, 0.0], 'obstacles': 0, 'mode': 'shadow'}
    huge = json.dumps({'state': 'ok', 'cameras': {'left': {'fps': 10**400, 'obstacles': True}}})
    assert status_view(huge)['fps'] == [0.0, 0.0]
    assert status_view(huge)['obstacles'] == 0


def test_the_state_carries_it_every_second_and_at_once_when_its_state_changes():
    keeper = StatusKeeper(start=0.0)
    assert keeper.view(0.5) is None  # nothing heard yet, not stale yet
    keeper.take(status(), 1.0)
    assert keeper.view(1.0)['state'] == 'ok'
    keeper.take(status(left_obstacles=9), 1.5)
    assert keeper.view(1.5) is None  # the same state, within a second
    assert keeper.view(2.0)['obstacles'] == 10
    keeper.take(status('degraded'), 2.2)
    assert keeper.view(2.2)['state'] == 'degraded'  # a new state goes at once


def test_a_broken_status_keeps_the_last_good_one_and_a_stale_one_is_down():
    keeper = StatusKeeper(start=0.0)
    keeper.take(status('learning'), 1.0)
    keeper.take('{"state": ', 2.0)
    assert keeper.current(3.5)['state'] == 'learning'
    assert keeper.current(4.5) == {'state': 'down', 'fps': [0.0, 0.0], 'obstacles': 0,
                                   'mode': 'shadow'}  # fmt: skip
    assert keeper.view(4.5)['state'] == 'down'
    keeper.take(status(), 5.0)
    assert keeper.view(5.0)['state'] == 'ok'


def test_never_heard_is_down_after_the_stale_time():
    keeper = StatusKeeper(start=10.0)
    assert keeper.view(12.9) is None
    assert keeper.view(13.1)['state'] == 'down'


def test_the_layer_has_points_and_near_flags_rounded_to_cm():
    rows = [[0.624, -0.711, 0.0, 0.0], [0.6449, -0.7351, 0.12, 1.0], [np.nan, 0.1, 0.0, 1.0]]
    xy, near = obstacles(cloud(rows))
    assert xy.shape == (2, 2)  # the point that is not finite is left out
    assert near.tolist() == [False, True]
    frame = json.loads(layer_payload(cloud(rows)))
    assert frame == {'layer': 'side_camera', 'points': [[0.62, -0.71], [0.64, -0.74]],
                     'near': [False, True]}  # fmt: skip
    assert json.loads(layer_payload(cloud([]))) == {
        'layer': 'side_camera',
        'points': [],
        'near': [],
    }


def test_the_layer_is_thinned_evenly_keeping_each_point_with_its_flag():
    count = 1000
    xy = np.column_stack([np.arange(count) * 0.01, np.zeros(count)])
    near = np.arange(count) % 2 == 1
    frame = layer_json(xy, near)
    assert len(frame['points']) == len(frame['near']) == MAX_POINTS
    assert frame['points'][0] == [0.0, 0.0]
    assert frame['points'][-1] == [9.99, 0.0]
    for (x, _), flag in zip(frame['points'], frame['near']):
        assert flag == (round(x * 100) % 2 == 1)


def test_a_cloud_without_near_has_no_near_points_and_one_without_xy_is_refused():
    plain = {name: FIELDS[name] for name in 'xyz'}
    _, near = obstacles(cloud([[1.0, 2.0, 0.0, 1.0]], plain))
    assert near.tolist() == [False]
    with pytest.raises(CloudError):
        obstacles(cloud([[1.0, 2.0, 0.0, 1.0]], {'x': FIELDS['x'], 'near': FIELDS['near']}))


def test_the_stream_selection_takes_side_camera():
    wants = selection({'side_camera': True, 'field': True}, ('front',), 10.0)
    assert wants.side_camera and wants.field
    assert not selection({'side_camera': 'yes'}, ('front',), 10.0).side_camera
    assert not selection({'side_camera': False}, ('front',), 10.0, wants).side_camera


class FakeNode:
    """Records what a side-camera class subscribes."""

    def __init__(self):
        self.subscriptions = []

    def create_subscription(self, kind, topic, callback, qos):
        self.subscriptions.append(topic)
        return topic

    def destroy_subscription(self, subscription):
        self.subscriptions.remove(subscription)

    def guarded(self, callback):
        return callback


def test_nothing_is_listed_subscribed_or_sent_without_the_topics():
    node, sent = FakeNode(), []
    layer = SideCameraLayer(node, '', 'base_link', lambda *frame: sent.append(frame) or True)
    status_in = SideCameraStatus(node, '')
    layer.follow(Wants(side_camera=True).side_camera)
    assert layer.offered == []
    assert layer.state(100.0) == {}
    assert status_in.view(100.0) is None
    assert node.subscriptions == [] and sent == []
    state = state_json(Snapshot(seq=1, source='handheld'))
    assert 'side_camera' not in state and 'body_height' not in state


def test_the_state_carries_side_camera_and_body_height_when_given():
    view = status_view(status())
    state = state_json(Snapshot(seq=1, source='handheld', body_height=0.385, side_camera=view))
    assert state['body_height'] == 0.385
    assert state['side_camera'] == view
