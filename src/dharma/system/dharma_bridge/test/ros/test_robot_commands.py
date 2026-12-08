"""robot_command: the driver's Trigger services under robot.driver.namespace, a closed list."""

from __future__ import annotations

import time

from geometry_msgs.msg import Twist
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rig import FakeMux, Rig
from std_srvs.srv import Trigger

from dharma_bridge.core.elements import decode_json
from dharma_interfaces.msg import ControlStatus
from dharma_utils.ros import EVENTS
from dharma_utils.testing import Collector, Spinner, wait_for

NAMES = ['stand_up', 'sit_down', 'emergency_stop', 'slow']


class FakeDriver:
    """The driver's Trigger services under its namespace; slow takes 1 s to answer."""

    def __init__(self, namespace: str, names=NAMES):
        self.calls: list = []
        self.node = rclpy.create_node('fake_driver', namespace=namespace)
        for name in names:
            self.node.create_service(Trigger, name, self._answer(name))
        executor = SingleThreadedExecutor()  # its own: a slow answer never blocks the bridge
        executor.add_node(self.node)
        self.spinner = Spinner(executor)

    def close(self):
        self.spinner.stop()
        self.node.destroy_node()

    def _answer(self, name: str):
        def answer(_request, response):
            if name == 'slow':
                time.sleep(1.0)
            self.calls.append(name)
            response.success = name != 'sit_down'
            response.message = 'not standing' if name == 'sit_down' else f'{name} done'
            return response

        return answer


@pytest.fixture
def driven(ros, request, tmp_path):
    """A bridge offering NAMES of the driver in /<rig>_dog, with a 0.3 s robot call timeout."""
    name = f'r{abs(hash(request.node.name)) % 10**8}'
    namespace = f'{name}_dog'
    made = Rig(
        name,
        tmp_path,
        [
            Parameter('robot.driver.namespace', value=namespace),
            Parameter('commands.robot_commands', value=NAMES),
            Parameter('commands.robot_call_timeout_sec', value=0.3),
        ],
    )
    made.driver_ns = namespace
    drivers: list = []

    def driver() -> FakeDriver:
        drivers.append(FakeDriver(namespace))
        wanted = f'/{namespace}/stand_up'
        assert wait_for(
            lambda: any(n == wanted for n, _ in made.node.get_service_names_and_types()), 3.0
        ), 'the bridge does not see the fake driver'
        return drivers[-1]

    yield made, driver
    for fake in drivers:
        fake.close()
    made.close()


def run(rig, pad, cid: int, args=None):
    rig.send(pad.command(cid, 'robot_command', args))
    done = rig.result(pad, cid)
    return not done.negative, decode_json(done.element)


def test_not_offered_without_a_list(rig):
    _, welcome = rig.connect()
    assert welcome['robot_commands'] == []
    assert 'robot_command' not in welcome['commands']


def test_offered_in_the_welcome(driven):
    rig, _ = driven
    _, welcome = rig.connect()
    assert welcome['robot_commands'] == NAMES
    assert 'robot_command' in welcome['commands']


def test_calls_the_driver_service(driven):
    rig, fake_driver = driven
    FakeMux(rig)
    driver = fake_driver()
    pad, _ = rig.connect()
    ok, body = run(rig, pad, 1, {'name': 'stand_up'})
    assert ok and body == {'id': 1, 'msg': 'stand_up done', 'data': {'name': 'stand_up'}}
    assert driver.calls == ['stand_up']


def test_a_refusal_of_the_driver_is_negative(driven):
    rig, fake_driver = driven
    FakeMux(rig)
    fake_driver()
    pad, _ = rig.connect()
    assert run(rig, pad, 2, {'name': 'sit_down'}) == (False, {'id': 2, 'msg': 'not standing'})


@pytest.mark.parametrize(
    ('args', 'msg'),
    [
        ({'name': 'jump'}, 'not a robot command: jump'),
        ({'name': '/control/estop/release'}, 'not a robot command: /control/estop/release'),
        ({}, 'robot_command needs args.name'),
    ],
)
def test_only_listed_names(driven, args, msg):
    rig, fake_driver = driven
    FakeMux(rig)
    driver = fake_driver()
    pad, _ = rig.connect()
    assert run(rig, pad, 3, args) == (False, {'id': 3, 'msg': msg})
    assert driver.calls == []


def test_a_listed_name_as_the_command(driven):
    # the app sends the name itself: {"name": "stand_up"}, the same as robot_command {name}
    rig, fake_driver = driven
    FakeMux(rig)
    driver = fake_driver()
    pad, _ = rig.connect()
    rig.send(pad.command(9, 'stand_up'))
    done = rig.result(pad, 9)
    assert not done.negative
    body = decode_json(done.element)
    assert body == {'id': 9, 'msg': 'stand_up done', 'data': {'name': 'stand_up'}}
    assert driver.calls == ['stand_up']
    rig.send(pad.command(10, 'jump'))
    done = rig.result(pad, 10)
    assert done.negative and decode_json(done.element) == {'id': 10, 'msg': 'unknown command'}
    assert driver.calls == ['stand_up']


def test_a_listed_emergency_stop_as_the_command_without_control_status(driven):
    rig, fake_driver = driven
    driver = fake_driver()
    pad, _ = rig.connect()
    rig.send(pad.command(11, 'emergency_stop'))
    done = rig.result(pad, 11)
    assert not done.negative and driver.calls == ['emergency_stop']
    assert wait_for(lambda: rig.remote_cmd.messages, 1.0), 'no zero command'


def test_a_missing_service(driven):
    rig, _ = driven
    FakeMux(rig)
    pad, _ = rig.connect()
    ok, body = run(rig, pad, 4, {'name': 'stand_up'})
    assert not ok and body['msg'] == f'/{rig.driver_ns}/stand_up is not available'


def test_the_call_timeout(driven):
    rig, fake_driver = driven
    FakeMux(rig)
    fake_driver()
    pad, _ = rig.connect()
    start = time.monotonic()
    ok, body = run(rig, pad, 5, {'name': 'slow'})
    assert not ok and body['msg'] == f'/{rig.driver_ns}/slow did not answer'
    assert time.monotonic() - start < 1.0


def test_refused_while_control_status_is_missing(driven):
    rig, fake_driver = driven
    driver = fake_driver()
    pad, _ = rig.connect()
    assert run(rig, pad, 6, {'name': 'stand_up'}) == (
        False,
        {'id': 6, 'msg': 'no control status'},
    )
    assert driver.calls == []


def test_emergency_stop_also_requests_the_dharma_estop(driven):
    rig, fake_driver = driven
    mux = FakeMux(rig)
    driver = fake_driver()
    pad, _ = rig.connect()
    ok, body = run(rig, pad, 7, {'name': 'emergency_stop'})
    assert ok and body['msg'] == 'emergency_stop done'
    assert driver.calls == ['emergency_stop'] and mux.requests == ['handheld']
    assert wait_for(lambda: rig.remote_cmd.messages, 1.0), 'no zero command'
    rig.state(pad, where=lambda s: s['estop'])


def test_emergency_stop_without_control_status(driven):
    rig, fake_driver = driven
    driver = fake_driver()
    pad, _ = rig.connect()
    ok, _ = run(rig, pad, 8, {'name': 'emergency_stop'})
    assert ok and driver.calls == ['emergency_stop']
    assert wait_for(lambda: rig.remote_cmd.messages, 1.0), 'no zero command'


def test_the_emergency_stop_client_is_made_at_start(driven):
    rig, _ = driven
    service = f'/{rig.driver_ns}/emergency_stop'

    def clients() -> list:
        return [n for n, _ in rig.node.get_client_names_and_types_by_node('bridge_node', rig.ns)]

    assert wait_for(lambda: service in clients(), 2.0), clients()
    assert f'/{rig.driver_ns}/stand_up' not in clients(), 'the others on their first call'


def test_sticks_behind_a_listed_emergency_stop_wait_for_its_hold(driven):
    rig, fake_driver = driven
    mux = FakeMux(rig)
    mux.mode, mux.source = ControlStatus.MODE_REMOTE, 'handheld'
    mux.publish()
    with rig.paused():  # every command the bridge publishes, not only the newest
        sent = Collector(rig.helper, Twist, 'control/remote/handheld/cmd_vel', EVENTS)
    driver = fake_driver()
    pad, _ = rig.connect()
    rig.state(pad, where=lambda s: s['mode'] == 'remote' and s['remote_source'] == 'handheld')
    with rig.paused():  # the executor waits: only the ingress thread handles the datagrams
        rig.send(pad.command(12, 'emergency_stop'))
        rig.send(pad.joystick(0.75, 0.0, 0.0))  # right behind it: published as a zero
        time.sleep(0.2)
    assert not rig.result(pad, 12).negative and driver.calls == ['emergency_stop']
    assert wait_for(lambda: len(sent.messages) >= 2, 1.0), 'the stick is not published'
    assert [m.linear.x for m in sent.messages] == [0.0] * len(sent.messages), 'not held'
