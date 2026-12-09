"""Estimation commands: localize, record_tags, trip_reset, record_ and clear_dock_pose."""

from __future__ import annotations

import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rig import FakeMux, Rig
from std_srvs.srv import Trigger

from dharma_bridge.core.elements import decode_json
from dharma_interfaces.msg import TripStatus
from dharma_utils.testing import Spinner, wait_for

SERVICES = {
    'localize': 'localization/start',
    'record_tags': 'localization/record_tags',
    'trip_reset': 'odometry/trip_reset',
    'record_dock_pose': 'localization/record_dock_pose',
    'clear_dock_pose': 'site/clear_dock_pose',
}
NAMES = tuple(SERVICES.values())
DOCK_POSE = {'record_dock_pose', 'clear_dock_pose'}


class FakeEstimation:
    """The localization and odometry Trigger services, recording their calls."""

    def __init__(self, node, names=NAMES, delay: float = 0.0):
        self.calls: list = []
        self.delay = delay
        for name in names:
            node.create_service(Trigger, name, self._answer(name))

    def _answer(self, name: str):
        def answer(_request, response):
            time.sleep(self.delay)  # a service that takes its time, as record_tags does
            self.calls.append(name)
            response.success, response.message = True, f'{name} done'
            return response

        return answer


def run(rig, pad, cid: int, name: str, timeout: float = 3.0):
    rig.send(pad.command(cid, name))
    done = rig.result(pad, cid, timeout)
    return not done.negative, decode_json(done.element)['msg']


def test_offered_without_trip_meter(rig):
    _, welcome = rig.connect()
    assert 'localize' in welcome['commands'] and 'record_tags' in welcome['commands']
    assert 'trip_reset' not in welcome['commands']
    assert not DOCK_POSE & set(welcome['commands'])  # no localization/record_dock_pose


def test_dock_pose_offered_while_localization_records_it(rig):
    with rig.paused():
        FakeEstimation(rig.helper, ('localization/record_dock_pose',))
    assert wait_for(lambda: 'record_dock_pose' in rig.node._commands.offered(), 3.0)
    _, welcome = rig.connect()
    assert set(welcome['commands']) >= DOCK_POSE


def test_trip_reset_offered_with_trip_meter(rig):
    rig.trip.publish(TripStatus(distance=1.0))
    assert wait_for(lambda: rig.node._inputs.trip is not None, 2.0)
    _, welcome = rig.connect()
    assert 'trip_reset' in welcome['commands']


@pytest.mark.parametrize('name', sorted(SERVICES))
def test_commands_call_their_service(rig, name):
    FakeMux(rig)
    with rig.paused():
        stack = FakeEstimation(rig.helper)
    pad, _ = rig.connect()
    assert run(rig, pad, 1, name) == (True, f'{SERVICES[name]} done')
    assert stack.calls == [SERVICES[name]]


def test_without_localization(rig):
    FakeMux(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 2, 'localize') == (False, 'localization/start is not available')


@pytest.fixture
def slow(ros, tmp_path):
    """A bridge with a short call timeout; record_tags and record_dock_pose take 1 s."""
    made = Rig('bslowtags', tmp_path, [Parameter('commands.call_timeout_sec', value=0.3)])
    node = rclpy.create_node('slow_localization', namespace=made.ns)
    slow_ones = ('localization/record_tags', 'localization/record_dock_pose')
    stack = FakeEstimation(node, slow_ones, delay=1.0)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = Spinner(executor)
    yield made, stack
    spinner.stop()
    node.destroy_node()
    made.close()


def test_record_tags_waits_for_the_recording(slow):
    rig, stack = slow
    FakeMux(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 3, 'record_tags', timeout=5.0) == (
        True,
        'localization/record_tags done',
    )
    assert stack.calls == ['localization/record_tags']


def test_record_dock_pose_waits_for_its_answer(slow):
    rig, stack = slow
    FakeMux(rig)
    pad, _ = rig.connect()
    assert run(rig, pad, 4, 'record_dock_pose', timeout=5.0) == (
        True,
        'localization/record_dock_pose done',
    )
    assert stack.calls == ['localization/record_dock_pose']
