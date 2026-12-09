"""set_controller, the controller fields of the state and the controller plan stream."""

from __future__ import annotations

import json
import struct

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import pytest
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rig import FakeMux
from std_msgs.msg import Header, String
from test_session_streams import frame

from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.types import TypeId
from dharma_interfaces.msg import NavigationStatus
from dharma_utils.ros import LATCHED

OFFERED = ['holonomic', 'neupan']


class FakeFollower:
    """A stand-in path_follower_node: the controller parameter and navigation/controller."""

    def __init__(self, rig, controller: str = 'holonomic'):
        self.node = rclpy.create_node('path_follower_node', namespace=rig.ns)
        self.node.declare_parameter('controller', controller)
        self.node.add_on_set_parameters_callback(self._on_set)
        self.info = self.node.create_publisher(String, 'navigation/controller', LATCHED)
        self.plan = self.node.create_publisher(Path, 'navigation/controller_plan', 5)
        self.publish(controller)
        rig.executor.add_node(self.node)

    def publish(self, controller: str, status=None, shift=None):
        body = {'controllers': OFFERED, 'controller': controller, 'status': status}
        if shift is not None:
            body['path_shift'] = shift
        self.info.publish(String(data=json.dumps(body)))

    def _on_set(self, params):
        for param in params:
            if param.name == 'controller':
                status = {'solve_ms': 40.0, 'min_distance': None, 'ok': True}
                self.publish(param.value, status if param.value == 'neupan' else None)
        return SetParametersResult(successful=True)


@pytest.fixture
def follower(rig):
    fake = FakeFollower(rig)
    yield fake
    rig.executor.remove_node(fake.node)
    fake.node.destroy_node()


def run(rig, pad, cid: int, name: str, args=None):
    rig.send(pad.command(cid, name, args))
    done = rig.result(pad, cid)
    return not done.negative, decode_json(done.element)['msg']


def test_offered_and_in_the_state(rig, follower):
    FakeMux(rig)
    pad, welcome = rig.connect()
    assert 'set_controller' in welcome['commands']
    state = rig.state(pad, where=lambda s: s.get('controllers'), timeout=3.0)
    assert state['controllers'] == OFFERED and state['controller'] == 'holonomic'
    assert 'neupan' not in state


def test_path_shift_in_the_state(rig, follower):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s.get('controllers'), timeout=3.0)
    assert 'path_shift' not in rig.state(pad, timeout=3.0), 'not reported: not in the state'
    shift = {'active': True, 'offset': -0.45, 'target': -0.6, 'limit': 0.8}
    follower.publish('holonomic', shift=shift)
    state = rig.state(pad, where=lambda s: 'path_shift' in s, timeout=3.0)
    assert state['path_shift'] == shift


def test_set_controller_switches_the_follower(rig, follower):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s.get('controllers'), timeout=3.0)
    assert run(rig, pad, 1, 'set_controller', {'name': 'neupan'})[0]
    assert follower.node.get_parameter('controller').value == 'neupan'
    state = rig.state(pad, where=lambda s: s.get('controller') == 'neupan', timeout=3.0)
    assert state['neupan'] == {'solve_ms': 40.0, 'min_distance': None, 'ok': True}
    assert run(rig, pad, 2, 'set_controller', {'name': 'neupan'}) == (
        True, 'neupan drives already'
    )  # fmt: skip


def test_set_controller_refusals(rig, follower):
    FakeMux(rig)
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s.get('controllers'), timeout=3.0)
    ok, msg = run(rig, pad, 3, 'set_controller', {'name': 'mppi'})
    assert not ok and msg.startswith('controller mppi is unknown or not installed')
    assert run(rig, pad, 4, 'set_controller', {}) == (False, 'set_controller needs args.name')
    rig.nav.publish(NavigationStatus(state=NavigationStatus.FOLLOWING, count=4))
    rig.state(pad, where=lambda s: s.get('nav') == 'FOLLOWING', timeout=3.0)
    assert run(rig, pad, 5, 'set_controller', {'name': 'neupan'}) == (
        False, 'a route is running: stop it first'
    )  # fmt: skip
    assert follower.node.get_parameter('controller').value == 'holonomic'


def test_without_a_follower(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 6, 'set_controller', {'name': 'neupan'}) == (
        False, 'the path follower is not running'
    )  # fmt: skip


def path(points, frame_id='map') -> Path:
    header = Header(frame_id=frame_id)
    msg = Path(header=header)
    for x, y in points:
        pose = PoseStamped(header=header)
        pose.pose.position.x, pose.pose.position.y = x, y
        msg.poses.append(pose)
    return msg


def test_the_plan_stream(rig, follower):
    FakeMux(rig)
    pad, _ = rig.connect()
    follower.plan.publish(path([(1.0, 2.0), (1.5, 2.25)]))
    payload = frame(rig, pad, TypeId.M_NP_NA_1)
    assert struct.unpack('<4f', payload) == (1.0, 2.0, 1.5, 2.25)
    follower.plan.publish(path([]))
    assert frame(rig, pad, TypeId.M_NP_NA_1) == b'', 'an empty frame clears the line'
