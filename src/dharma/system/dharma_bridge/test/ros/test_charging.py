"""The robot's own charge task: sticks dropped, navigation paused, field off, routes wait."""

from __future__ import annotations

import time

import pytest
from rclpy.parameter import Parameter
from rig import FakeMux, FakeNavigation, Rig
from std_msgs.msg import String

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
