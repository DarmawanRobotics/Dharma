"""The robot's own charge task: sticks dropped, navigation paused, field off, e-stop reaches it."""

from __future__ import annotations

import threading
import time

import pytest
from rclpy.client import Client
from rclpy.node import Node
from rclpy.parameter import Parameter
from rig import FakeMux, FakeNavigation, Rig
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_bridge.core.elements import decode_json
from dharma_utils.ros import LATCHED
from dharma_utils.testing import wait_for


class Charging:
    """A bridge that reads charge_state of the driver in /<rig>_dog, and its latched publisher."""

    def __init__(self, name: str, tmp_path):
        self.rig = Rig(
            name,
            tmp_path,
            [
                Parameter('robot.driver.namespace', value=f'{name}_dog'),
                Parameter('drive.charge_state_topic', value='charge_state'),
            ],
        )
        with self.rig.paused():
            self.pub = self.rig.helper.create_publisher(
                String, f'/{name}_dog/charge_state', LATCHED
            )

    def say(self, state: str):
        self.pub.publish(String(data=state))

    def driver(self) -> list:
        """Serve the driver's emergency_stop; return its calls once the bridge sees it."""
        calls: list = []

        def answer(_request, response):
            calls.append('emergency_stop')
            response.success, response.message = True, 'soft emergency stop'
            return response

        service = f'{self.rig.ns}_dog/emergency_stop'
        with self.rig.paused():
            self.rig.helper.create_service(Trigger, service, answer)
        names = self.rig.node.get_service_names_and_types
        assert wait_for(lambda: any(n == service for n, _ in names()), 3.0)
        return calls


@pytest.fixture
def charging(ros, request, tmp_path):
    made = Charging(f'c{abs(hash(request.node.name)) % 10**8}', tmp_path)
    yield made
    made.rig.close()


def run(rig, pad, cid: int, name: str, args=None):
    rig.send(pad.command(cid, name, args))
    done = rig.result(pad, cid)
    return not done.negative, decode_json(done.element)['msg']


def stick_forwarded(rig, pad) -> bool:
    before = len(rig.remote_cmd.messages)
    rig.send(pad.joystick(0.5, 0.0, 0.0))
    return wait_for(lambda: len(rig.remote_cmd.messages) > before, 1.0)


def test_sticks_dropped_and_field_off_while_the_task_runs(charging):
    rig = charging.rig
    FakeMux(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 1, 'set_mode', {'mode': 'remote'})[0]
    charging.say('idle')
    state = rig.state(pad, where=lambda s: s.get('charge') == 'idle' and s['mode'] == 'remote')
    assert state['field'] == 'clear'
    assert stick_forwarded(rig, pad)
    charging.say('docking')
    state = rig.state(pad, where=lambda s: s.get('charge') == 'docking')
    assert state['field'] == 'off' and state['mode'] == 'remote'
    time.sleep(0.4)  # the single zero after the last forwarded stick
    assert not stick_forwarded(rig, pad)
    charging.say('idle')
    assert rig.state(pad, where=lambda s: s.get('charge') == 'idle')['field'] == 'clear'
    assert stick_forwarded(rig, pad)


def test_navigation_paused_once_when_the_task_begins(charging):
    nav = FakeNavigation(charging.rig)
    charging.say('docking')
    assert wait_for(lambda: nav.calls == ['pause'], 2.0)
    charging.say('charging')
    time.sleep(0.3)
    assert nav.calls == ['pause'], 'once per task'
    charging.say('idle')
    time.sleep(0.2)
    charging.say('undocking')
    assert wait_for(lambda: nav.calls == ['pause', 'pause'], 2.0)


def test_routes_wait_while_the_task_runs(charging):
    rig = charging.rig
    FakeMux(rig)
    nav = FakeNavigation(rig)
    pad, _ = rig.connect()
    charging.say('charging')
    rig.state(pad, where=lambda s: s.get('charge') == 'charging')
    refusal = "the robot's charge task runs (charging)"
    assert run(rig, pad, 1, 'nav_resume') == (False, refusal)
    assert run(rig, pad, 2, 'nav_start') == (False, refusal)
    assert run(rig, pad, 3, 'nav_stop') == (True, 'stop')
    charging.say('idle')
    rig.state(pad, where=lambda s: s.get('charge') == 'idle')
    assert run(rig, pad, 4, 'nav_resume') == (True, 'resume')
    assert nav.calls == ['pause', 'stop', 'resume']


def test_without_the_topic_nothing_changes(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    state = rig.state(pad, where=lambda s: s['control'] == 'ok')
    assert 'charge' not in state and state['field'] == 'clear'


def test_estop_calls_the_driver_emergency_stop_while_the_task_runs(charging):
    # the driver forwards no cmd_vel then, zeros neither: Dharma's e-stop alone would answer
    # 'e-stop engaged' while the robot's own program moves it
    rig = charging.rig
    mux = FakeMux(rig)
    stops = charging.driver()
    pad, _ = rig.connect()
    charging.say('undocking')
    rig.state(pad, where=lambda s: s.get('charge') == 'undocking')
    assert run(rig, pad, 1, 'estop') == (True, 'soft emergency stop')
    assert stops == ['emergency_stop']
    assert wait_for(lambda: mux.requests == ['handheld'], 1.0), "no request of Dharma's e-stop"
    assert rig.state(pad, where=lambda s: s['estop'])['charge'] == 'undocking'


def test_estop_leaves_the_driver_alone_without_a_task(charging):
    rig = charging.rig
    mux = FakeMux(rig)
    stops = charging.driver()
    pad, _ = rig.connect()
    charging.say('idle')
    rig.state(pad, where=lambda s: s.get('charge') == 'idle')
    assert run(rig, pad, 1, 'estop') == (True, 'e-stop engaged')
    assert stops == [] and mux.requests == ['handheld']


def test_estop_without_the_driver_service_is_negative_while_the_task_runs(charging):
    rig = charging.rig
    mux = FakeMux(rig)
    pad, _ = rig.connect()
    charging.say('charging')
    rig.state(pad, where=lambda s: s.get('charge') == 'charging')
    service = f'{rig.ns}_dog/emergency_stop'
    assert run(rig, pad, 1, 'estop') == (False, f'{service} is not available')
    assert wait_for(lambda: mux.requests == ['handheld'], 1.0), "Dharma's e-stop all the same"


def test_estop_reaches_the_driver_without_control_status(charging):
    rig = charging.rig
    stops = charging.driver()
    pad, _ = rig.connect()
    charging.say('docking')
    rig.state(pad, where=lambda s: s.get('charge') == 'docking' and s['control'] == 'unknown')
    assert run(rig, pad, 1, 'estop') == (True, 'soft emergency stop')
    assert stops == ['emergency_stop']
    assert wait_for(lambda: rig.remote_cmd.messages, 1.0), 'no zero command'


def test_a_stop_during_the_task_makes_and_calls_its_client_off_the_ingress_thread(
    ros, request, tmp_path, monkeypatch
):
    # Foxy's rclpy does not survive an entity made while the executor spins the node, and an
    # answer can beat a future registered from another thread: both stay on the executor
    seen: list = []
    create_client, call_async = Node.create_client, Client.call_async

    def made(node, srv_type, name, **kwargs):
        seen.append(('create_client', name, threading.current_thread().name))
        return create_client(node, srv_type, name, **kwargs)

    def called(client, srv_request):
        seen.append(('call_async', client.srv_name, threading.current_thread().name))
        return call_async(client, srv_request)

    monkeypatch.setattr(Node, 'create_client', made)
    monkeypatch.setattr(Client, 'call_async', called)
    charging = Charging(f'c{abs(hash(request.node.name)) % 10**8}', tmp_path)
    try:
        rig = charging.rig
        assert [k for k, n, _ in seen if n.endswith('_dog/emergency_stop')] == ['create_client']
        mux = FakeMux(rig)
        stops = charging.driver()
        pad, _ = rig.connect()
        charging.say('undocking')
        rig.state(pad, where=lambda s: s.get('charge') == 'undocking')
        for _ in range(3):  # the app's copies of one STOP
            rig.send(pad.command(1, 'estop'))
        assert decode_json(rig.result(pad, 1).element)['msg'] == 'soft emergency stop'
        assert stops == ['emergency_stop']
        assert wait_for(lambda: mux.requests == ['handheld'], 1.0)
    finally:
        charging.rig.close()
    driver = [k for k, n, _ in seen if n.endswith('_dog/emergency_stop')]
    assert driver == ['create_client', 'call_async'], 'one client, made at start; one call'
    assert all(thread != 'bridge_ingress' for *_, thread in seen), seen
