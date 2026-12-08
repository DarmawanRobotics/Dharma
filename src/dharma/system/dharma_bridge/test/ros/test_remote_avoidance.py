"""remote_avoidance: field.in_remote of the control mux for one session, restored at its end."""

from __future__ import annotations

import time

import pytest
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rig import PASSWORD, FakeMux, Rig

from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.types import TypeId
from dharma_utils.testing import Spinner, wait_for

NEEDS_ON = 'remote_avoidance needs args.on (true or false)'


class MuxParameters:
    """A stand-in control_mux_node with field.in_remote that records every set (or refuses it)."""

    def __init__(self, namespace: str, value: bool = True, refuse: str = ''):
        self.sets: list = []
        self.refuse = refuse
        self.node = rclpy.create_node('control_mux_node', namespace=namespace)
        self.node.declare_parameter('field.in_remote', value)
        self.node.add_on_set_parameters_callback(self._on_set)
        executor = SingleThreadedExecutor()  # its own: it still answers once the bridge is gone
        executor.add_node(self.node)
        self.spinner = Spinner(executor)

    @property
    def value(self) -> bool:
        return self.node.get_parameter('field.in_remote').value

    def close(self):
        self.spinner.stop()
        self.node.destroy_node()

    def _on_set(self, parameters):
        self.sets.extend(p.value for p in parameters)
        return SetParametersResult(successful=not self.refuse, reason=self.refuse)


def seen(rig, namespace: str) -> bool:
    """Return True once the bridge sees both parameter services of the stand-in mux."""
    names = {n for n, _ in rig.node.get_service_names_and_types()}
    wanted = {f'{namespace}/control_mux_node/{s}' for s in ('get_parameters', 'set_parameters')}
    return wanted <= names


@pytest.fixture
def mux(rig):
    """Make the stand-in control_mux_node in the rig's namespace; closed after the test."""
    made: list = []

    def make(value: bool = True, refuse: str = '') -> MuxParameters:
        made.append(MuxParameters(rig.ns, value, refuse))
        assert wait_for(lambda: seen(rig, rig.ns), 3.0), 'the bridge does not see the mux'
        return made[-1]

    yield make
    for fake in made:
        fake.close()


def run(rig, pad, cid: int, args=None):
    rig.send(pad.command(cid, 'remote_avoidance', args))
    done = rig.result(pad, cid)
    return not done.negative, decode_json(done.element)


def end(rig, pad):
    """End the session with a STOPDT act; its one zero says the bridge took it."""
    count = len(rig.remote_cmd.messages)
    rig.send(pad.stop())
    assert wait_for(lambda: len(rig.remote_cmd.messages) > count, 1.0), 'the session did not end'


def test_offered_in_the_welcome(rig):
    _, welcome = rig.connect()
    assert 'remote_avoidance' in welcome['commands']


def test_off_then_on(rig, mux):
    FakeMux(rig)
    params = mux()
    pad, _ = rig.connect()
    off = {'id': 1, 'msg': 'remote obstacle avoidance off', 'data': {'on': False}}
    assert run(rig, pad, 1, {'on': False}) == (True, off)
    assert params.value is False
    on = {'id': 2, 'msg': 'remote obstacle avoidance on', 'data': {'on': True}}
    assert run(rig, pad, 2, {'on': True}) == (True, on)
    assert params.value is True and params.sets == [False, True]


@pytest.mark.parametrize(
    'args', [None, {}, {'on': None}, {'on': 'false'}, {'on': 0}, {'on': 1}, {'enabled': True}]
)
def test_refused_without_a_call_unless_on_is_a_bool(rig, mux, args):
    FakeMux(rig)
    params = mux()
    pad, _ = rig.connect()
    assert run(rig, pad, 3, args) == (False, {'id': 3, 'msg': NEEDS_ON})
    assert 'control_mux_node/get_parameters' not in rig.node._commands._clients._clients
    assert params.sets == [] and params.value is True


def test_without_the_mux(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    msg = 'control_mux_node/get_parameters is not available'
    assert run(rig, pad, 4, {'on': False}) == (False, {'id': 4, 'msg': msg})


def test_refused_while_control_status_is_missing(rig, mux):
    params = mux()
    pad, _ = rig.connect()
    assert run(rig, pad, 5, {'on': False}) == (False, {'id': 5, 'msg': 'no control status'})
    assert params.sets == []


def test_a_refusal_of_the_mux_is_negative_and_not_restored(rig, mux):
    FakeMux(rig)
    params = mux(refuse='field.in_remote is locked')
    pad, _ = rig.connect()
    refused = {'id': 6, 'msg': 'field.in_remote is locked'}
    assert run(rig, pad, 6, {'on': False}) == (False, refused)
    end(rig, pad)
    time.sleep(0.3)
    assert params.sets == [False] and params.value is True


@pytest.mark.parametrize('before', [True, False])
def test_the_session_end_restores_the_value_from_before(rig, mux, before):
    FakeMux(rig)
    params = mux(before)
    pad, _ = rig.connect()
    for cid, on in enumerate((not before, before, not before), start=7):
        assert run(rig, pad, cid, {'on': on})[0]
    assert params.value is (not before)
    end(rig, pad)
    assert wait_for(lambda: params.value is before, 2.0), 'not restored'
    time.sleep(0.3)
    assert params.sets == [not before, before, not before, before], 'restored once'


def test_no_restore_when_unchanged(rig, mux):
    FakeMux(rig)
    params = mux()
    pad, _ = rig.connect()
    on = {'id': 10, 'msg': 'remote obstacle avoidance on', 'data': {'on': True}}
    assert run(rig, pad, 10, {'on': True}) == (True, on)
    end(rig, pad)
    time.sleep(0.3)
    assert params.sets == [True] and params.value is True


def test_an_app_restart_restores(rig, mux):
    FakeMux(rig)
    params = mux()
    pad, _ = rig.connect()
    assert run(rig, pad, 11, {'on': False})[0]
    again = rig.handheld()  # a new session from the same address replaces the live one
    time.sleep(0.25)  # one new key agreement per address every 0.2 s
    rig.send(again.startdt())
    rig.receive(until=lambda d: bool(d) and again.accept(d[-1]))
    assert again.channel is not None, 'no handshake answer'
    rig.send(again.session_open(PASSWORD))
    rig.expect(again, TypeId.C_SO_NA_1)
    assert wait_for(lambda: params.value is True, 2.0), 'not restored'


def test_the_shutdown_restores(rig, mux):
    FakeMux(rig)
    params = mux()
    pad, _ = rig.connect()
    assert run(rig, pad, 12, {'on': False})[0]
    rig.node.run_shutdown_hooks()
    assert wait_for(lambda: params.value is True, 2.0), 'not restored'


def test_destroying_the_node_restores(ros, tmp_path):
    rig = Rig('avoid_destroy', tmp_path)
    params = MuxParameters(rig.ns)
    try:
        try:
            FakeMux(rig)
            assert wait_for(lambda: seen(rig, rig.ns), 3.0), 'the bridge does not see the mux'
            pad, _ = rig.connect()
            assert run(rig, pad, 13, {'on': False})[0]
        finally:
            rig.close()  # destroy_node without the shutdown hooks, the session still live
        assert wait_for(lambda: params.value is True, 2.0), 'not restored'
    finally:
        params.close()
