"""features: make_room, retreat and the side camera, read, set and kept from the app."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters, SetParametersAtomically

from dharma_bridge.core import features as core
from dharma_bridge.core.commands import Command
from dharma_bridge.utils.features import Features, plain
from dharma_bridge.utils.field_size import read_tuning, write_tuning

FOLLOWER = '/**/path_follower_node'
SIDE = '/**/side_camera'
S10 = {  # the S10 profile's values
    'make_room.enabled': True,
    'make_room.pre_turn_distance': 0.10,
    'make_room.max_distance': 0.70,
    'retreat.enabled': True,
    'retreat.distance': 0.30,
    'retreat.max_angle_deg': 60.0,
    'retreat.after_sec': 2.0,
}
READ = {
    'make_room': {
        'available': True,
        'enabled': True,
        'pre_turn_distance': 0.1,
        'max_distance': 0.7,
    },
    'retreat': {
        'available': True,
        'enabled': True,
        'distance': 0.3,
        'max_angle_deg': 60.0,
        'after_sec': 2.0,
    },
    'side_camera': {'available': True, 'enabled': True, 'mode': 'shadow'},
}


def value(v) -> ParameterValue:
    if isinstance(v, bool):
        return ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v)
    return ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(v))


def given(param) -> object:
    v = param.value
    return v.bool_value if v.type == ParameterType.PARAMETER_BOOL else v.double_value


class ParamNode:
    """A node's parameter services: get (empty when one is not declared), set, set atomically."""

    def __init__(self, params: dict, refuse: str = ''):
        self.params, self.refuse, self.sets = dict(params), refuse, []

    def get(self, request):
        if any(n not in self.params for n in request.names):
            return GetParameters.Response()  # rclpy: an undeclared name gives no values
        return GetParameters.Response(values=[value(self.params[n]) for n in request.names])

    def set(self, request, atomic: bool):
        self.sets.append({p.name: given(p) for p in request.parameters})
        ok = not self.refuse
        if ok:
            self.params.update(self.sets[-1])
        result = SetParametersResult(successful=ok, reason=self.refuse)
        if atomic:
            return SetParametersAtomically.Response(result=result)
        return SetParameters.Response(results=[result] * len(request.parameters))


class Clients:
    def __init__(self, nodes: dict):
        self.nodes, self.calls = nodes, []

    def call(self, kind, name, request, timeout, now):
        node_name, _, service = name.rpartition('/')
        node = self.nodes.get(node_name)
        if node is None:
            return None
        self.calls.append(name)
        if service == 'get_parameters':
            response = node.get(request)
        else:
            response = node.set(request, atomic=service == 'set_parameters_atomically')
        return SimpleNamespace(poll=lambda now: (True, response))


class Node:
    def __init__(self, side: bool = True, status: int = 0):
        self.side, self.status, self.timers = side, status, []
        self.log = Log()

    def every(self, period, callback, steady=False):
        self.timers.append(callback)

    def get_node_names_and_namespaces(self):
        return [('bridge_node', '/'), *([('side_camera', '/')] if self.side else [])]

    def count_publishers(self, topic):
        return self.status if topic == '/side_camera/status' else 0


class Log:
    def __init__(self):
        self.errors, self.warnings = [], []

    def error(self, message, **kw):
        self.errors.append(message)

    def warning(self, message, **kw):
        self.warnings.append(message)


class Commands:
    def __init__(self):
        self.answers = []

    def finish(self, cid, ok, msg, data=None):
        self.answers.append((ok, msg, data))

    def running(self, cid, job, poll):
        while not poll(job, 0.0):
            pass


def rig(tmp_path, follower=S10, side=True, nav='INACTIVE', tuning=None):
    nodes = {'path_follower_node': ParamNode(follower)}
    if side:
        nodes['/side_camera'] = ParamNode({'enabled': True})
    node, commands, clients = Node(side=side), Commands(), Clients(nodes)
    inputs = SimpleNamespace(nav=SimpleNamespace(state=nav))
    path = tuning or str(tmp_path / 'tuning.yaml')
    cfg = SimpleNamespace(follower_node='path_follower_node', tuning_file=path)
    cfg.call_timeout_sec = 2.0
    features = Features(node, commands, inputs, clients, cfg)
    return features, commands, nodes, clients


def run(features, commands, args) -> tuple:
    features.handlers()['features'](Command(7, 'features', args), 0.0)
    return commands.answers[-1]


def test_read_answers_every_feature(tmp_path):
    features, commands, _, _ = rig(tmp_path)
    assert run(features, commands, {}) == (True, 'features', READ)
    assert not (tmp_path / 'tuning.yaml').exists()  # a read writes nothing


def test_partial_set_sends_only_the_change_and_keeps_it(tmp_path):
    features, commands, nodes, _ = rig(tmp_path)
    write_tuning(str(tmp_path / 'tuning.yaml'), {'/**/control_mux_node': {'ros__parameters': {}}})
    change = {'make_room': {'pre_turn_distance': 0.15}, 'side_camera': {'enabled': False}}
    ok, msg, data = run(features, commands, change)
    assert (ok, msg) == (True, 'features set and saved')
    assert nodes['path_follower_node'].sets == [{'make_room.pre_turn_distance': 0.15}]
    assert nodes['/side_camera'].sets == [{'enabled': False}]
    assert data['make_room']['pre_turn_distance'] == 0.15 and data['saved'] is True
    assert data['side_camera'] == {'available': True, 'enabled': False, 'mode': 'shadow'}
    assert data['retreat'] == READ['retreat']
    kept = read_tuning(str(tmp_path / 'tuning.yaml'))
    room = {'enabled': True, 'pre_turn_distance': 0.15, 'max_distance': 0.7}
    assert kept[FOLLOWER] == {'ros__parameters': {'make_room': room}}  # retreat untouched
    assert kept[SIDE] == {'ros__parameters': {'enabled': False}}
    assert '/**/control_mux_node' in kept


@pytest.mark.parametrize(
    ('args', 'reason'),
    [
        (
            {'make_room': {'pre_turn_distance': 0.31}},
            'make_room.pre_turn_distance must be 0..0.3 m',
        ),
        ({'make_room': {'max_distance': 0.15}}, 'make_room.max_distance must be 0.2..1 m'),
        ({'retreat': {'distance': 0.55}}, 'retreat.distance must be 0.1..0.5 m'),
        ({'retreat': {'max_angle_deg': 80}}, 'retreat.max_angle_deg must be 0..75 deg'),
        ({'retreat': {'after_sec': 0.2}}, 'retreat.after_sec must be 0.5..5 s'),
        ({'retreat': {'distance': float('nan')}}, 'retreat.distance must be 0.1..0.5 m'),
        ({'retreat': {'distance': True}}, 'retreat.distance must be a number'),
        ({'retreat': {'enabled': 1}}, 'retreat.enabled must be true or false'),
        (
            {'retreat': {'speed': 0.2}},
            'retreat knows enabled, distance, max_angle_deg, after_sec, not speed',
        ),
        ({'retreat': True}, 'retreat takes an object of its keys'),
        ({'side_camera': {'mode': 'brake'}}, 'side camera braking is not validated'),
        ({'side_camera': {'mode': 'x'}}, "side_camera.mode is 'shadow' only"),
        ({'wheels': {}}, 'features knows make_room, retreat, side_camera, not wheels'),
        ({'reset': True, 'retreat': {}}, 'features reset is {"reset": true} alone'),
        ({'reset': False}, 'features reset is {"reset": true} alone'),
    ],
)
def test_refused_before_any_call(tmp_path, args, reason):
    features, commands, _, clients = rig(tmp_path)
    assert run(features, commands, args) == (False, reason, None)
    assert clients.calls == []


def test_boundaries_and_shadow_are_accepted():
    assert core.features_refusal({'make_room': {'pre_turn_distance': 0.0}}) is None
    assert core.features_refusal({'make_room': {'max_distance': 1}}) is None
    assert core.features_refusal({'retreat': {'max_angle_deg': 75, 'distance': 0.1}}) is None
    assert core.features_refusal({'side_camera': {'mode': 'shadow', 'enabled': True}}) is None
    assert core.wanted({'side_camera': {'mode': 'shadow'}, 'retreat': {}}) == {}


@pytest.mark.parametrize('state', ['FOLLOWING', 'BLOCKED', 'PAUSED', 'JOINING'])
def test_make_room_and_retreat_wait_while_the_robot_drives(tmp_path, state):
    features, commands, _, clients = rig(tmp_path, nav=state)
    assert run(features, commands, {'retreat': {'enabled': False}}) == (
        False,
        'not while the robot drives: stop first',
        None,
    )
    assert clients.calls == []
    assert run(features, commands, {})[0]  # a read goes on
    ok, _, data = run(features, commands, {'side_camera': {'enabled': False}})
    assert ok and data['side_camera']['enabled'] is False  # shadow mode: never drives anything


def test_reset_forgets_the_saved_values_only(tmp_path):
    path = str(tmp_path / 'tuning.yaml')
    follower = {'make_room': {'pre_turn_distance': 0.2, 'speed': 0.2}, 'speed': {'cruise': 0.5}}
    write_tuning(path, {
        FOLLOWER: {'ros__parameters': {**follower, 'retreat.enabled': False}},
        SIDE: {'ros__parameters': {'enabled': False}},
        '/**/control_mux_node': {'ros__parameters': {'field': {'margin': 0.07}}},
    })  # fmt: skip
    features, commands, nodes, _ = rig(tmp_path)
    ok, msg, data = run(features, commands, {'reset': True})
    assert (ok, msg) == (
        True,
        "saved features removed: the robot profile's apply after Dharma restarts",
    )
    assert data == {**READ, 'saved': True}  # the values in use stay until Dharma restarts
    assert nodes['path_follower_node'].sets == [] and nodes['/side_camera'].sets == []
    kept = read_tuning(path)
    assert kept[FOLLOWER] == {
        'ros__parameters': {'make_room': {'speed': 0.2}, 'speed': {'cruise': 0.5}}
    }
    assert SIDE not in kept and '/**/control_mux_node' in kept


def test_not_saved_still_applies(tmp_path):
    blocked = tmp_path / 'file'
    blocked.write_text('x')
    features, commands, nodes, _ = rig(tmp_path, tuning=str(blocked / 'tuning.yaml'))
    ok, msg, data = run(features, commands, {'retreat': {'distance': 0.4}})
    assert ok and msg.startswith('features set, not saved: ')
    assert data['saved'] is False and data['retreat']['distance'] == 0.4
    assert nodes['path_follower_node'].params['retreat.distance'] == 0.4
    assert features.log.errors == ['features not saved']
    broken = tmp_path / 'broken.yaml'
    broken.write_text('- not\n- a mapping\n')
    features, commands, _, _ = rig(tmp_path, tuning=str(broken))
    ok, msg, data = run(features, commands, {'reset': True})
    assert ok and msg.startswith('saved features not removed: ') and data['saved'] is False
    assert broken.read_text() == '- not\n- a mapping\n'  # a broken file is never overwritten


def test_unavailable_features(tmp_path):
    room = {k: v for k, v in S10.items() if k.startswith('make_room.')}  # no retreat
    features, commands, _, _ = rig(tmp_path, follower=room, side=False)
    ok, _, data = run(features, commands, {})
    assert ok and data['make_room'] == READ['make_room']
    assert data['retreat'] == {'available': False}
    assert data['side_camera'] == {'available': False}
    refused = run(features, commands, {'side_camera': {'enabled': False}})
    assert refused == (False, 'side_camera is not available on this robot', None)
    refused = run(features, commands, {'retreat': {'enabled': False}})
    assert refused == (False, 'retreat is not available on this robot', None)


def test_a_refused_set_answers_the_reason(tmp_path):
    features, commands, nodes, _ = rig(tmp_path)
    nodes['path_follower_node'].refuse = 'make_room.max_distance: out of range'
    assert run(features, commands, {'make_room': {'max_distance': 0.9}}) == (
        False,
        'make_room.max_distance: out of range',
        None,
    )
    assert not (tmp_path / 'tuning.yaml').exists()


def test_the_welcome_lists_features_only_when_one_is_there(tmp_path):
    features, _, nodes, _ = rig(tmp_path, side=False)
    assert features.hidden() == ('features',)  # nothing looked up yet
    (probe,) = features._node.timers
    probe()
    assert features.hidden() == ()
    assert features.present == {'make_room': True, 'retreat': True, 'side_camera': False}
    nodes['path_follower_node'].params = {}
    probe()  # not due yet: nothing looked up, nothing changes
    assert features.hidden() == ()
    nodes['path_follower_node'].params = {}  # an older follower: no make_room, no retreat
    features._probe_due = 0.0
    probe()
    assert features.hidden() == ('features',)
    features._node.status = 1  # the side camera's status has a publisher
    features._probe_due = 0.0
    probe()
    assert features.hidden() == () and features.present['side_camera']
    del nodes['path_follower_node']  # no follower at all
    features._probe_due = 0.0
    probe()
    assert features.present == {'make_room': False, 'retreat': False, 'side_camera': True}


def test_parameter_values():
    assert plain(value(True)) is True and plain(value(0.25)) == 0.25
    integer = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=60)
    assert plain(integer) == 60.0
    assert plain(ParameterValue()) is None
    retreat = {'enabled': True, 'distance': 0.3, 'max_angle_deg': 60.0, 'after_sec': 2.0}
    assert core.feature_values('retreat', [True, 0.3, 60.0, 2.0]) == retreat
    assert core.feature_values('retreat', [True, 0.3]) is None
    assert core.feature_values('retreat', [1.0, 0.3, 60.0]) is None
    assert core.feature_values('side_camera', [False]) == {'enabled': False, 'mode': 'shadow'}


def test_tuned_keeps_one_nested_spelling():
    data = {FOLLOWER: {'ros__parameters': {'make_room.enabled': False, 'other': 1}}}
    out = core.tuned(data, FOLLOWER, {'make_room.enabled': True, 'make_room.max_distance': 0.5})
    assert out[FOLLOWER]['ros__parameters'] == {
        'other': 1,
        'make_room': {'enabled': True, 'max_distance': 0.5},
    }
    out = core.tuned(out, FOLLOWER, core.forgotten(['make_room']))
    assert out[FOLLOWER]['ros__parameters'] == {'other': 1}
    assert (
        core.tuned({SIDE: {'ros__parameters': {'enabled': True}}}, SIDE, {'enabled': None}) == {}
    )
