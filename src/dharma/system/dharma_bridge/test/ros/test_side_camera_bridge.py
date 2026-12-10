"""The side-camera node and the body height through the bridge: state fields and the layer."""

from __future__ import annotations

import json

import numpy as np
from rclpy.parameter import Parameter
from rig import Rig
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32, String
from test_layers import connect, frames

from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.types import TypeId
from dharma_utils.ros import COMMAND
from dharma_utils.testing import wait_for

TOPICS = [
    Parameter('telemetry.body_height_topic', value='s10/height'),
    Parameter('side_camera.status_topic', value='side_camera/status'),
    Parameter('side_camera.obstacles_topic', value='side_camera/obstacles'),
]
CAMERAS = {'left': {'fps': 2.0, 'obstacles': 1}, 'right': {'fps': 1.96, 'obstacles': 0}}
STATUS = {'state': 'learning', 'shadow': True, 'cameras': CAMERAS}


def obstacle_cloud(rows) -> PointCloud2:
    msg = PointCloud2()
    msg.header.frame_id = 'base_link'
    msg.height, msg.width = 1, len(rows)
    msg.fields = [
        PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate(('x', 'y', 'z', 'near'))
    ]
    msg.point_step, msg.row_step = 16, 16 * len(rows)
    msg.data = np.asarray(rows, dtype='<f4').tobytes()
    return msg


def test_body_height_side_camera_and_its_layer(ros, tmp_path):
    rig = Rig('sidecam', tmp_path, TOPICS)
    try:
        helper = rig.helper.node
        with rig.paused():
            height = helper.create_publisher(Float32, 's10/height', COMMAND)
            status = helper.create_publisher(String, 'side_camera/status', COMMAND)
            cloud = helper.create_publisher(PointCloud2, 'side_camera/obstacles', COMMAND)
            text = json.dumps(STATUS)
            msg = obstacle_cloud([[0.62, -0.71, 0.0, 0.0], [0.64, -0.73, 0.1, 1.0]])
            helper.create_timer(0.1, lambda: height.publish(Float32(data=0.3851)))
            helper.create_timer(0.2, lambda: status.publish(String(data=text)))
            helper.create_timer(0.1, lambda: cloud.publish(msg))
        topic = f'{rig.ns}/side_camera/obstacles'
        pad, welcome = connect(rig, {})
        assert welcome['layers'] == ['lidar', 'field', 'side_camera']
        state = rig.state(pad, lambda s: 'body_height' in s)
        assert state['body_height'] == 0.385
        state = rig.state(pad, lambda s: 'side_camera' in s)
        assert state['side_camera'] == {
            'state': 'learning',
            'fps': [2.0, 2.0],
            'obstacles': 1,
            'mode': 'shadow',
        }
        assert state['layers']['side_camera'] == {'state': 'off'}
        assert helper.count_subscribers(topic) == 0
        rig.send(pad.say(TypeId.C_SS_NA_1, encode_json({'side_camera': True})))
        layer = json.loads(frames(rig, pad, TypeId.M_SC_NA_1)[0])
        assert layer == {'layer': 'side_camera', 'points': [[0.62, -0.71], [0.64, -0.73]],
                         'near': [False, True]}  # fmt: skip
        rig.state(pad, lambda s: s['layers']['side_camera']['state'] == 'ok')
        rig.send(pad.stop())
        assert wait_for(lambda: helper.count_subscribers(topic) == 0, 3.0)
    finally:
        rig.close()


def test_without_the_topics_nothing_is_listed_or_sent(ros, tmp_path):
    rig = Rig('nosidecam', tmp_path)
    try:
        pad, welcome = connect(rig, {'side_camera': True})
        assert 'side_camera' not in welcome['layers']
        for _ in range(12):  # more than a second of states
            state = rig.state(pad)
            assert 'side_camera' not in state and 'body_height' not in state
            assert 'side_camera' not in state['layers']
    finally:
        rig.close()
