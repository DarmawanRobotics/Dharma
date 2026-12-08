"""remote_avoidance without ROS spinning: the requests, the answers and the session's restore."""

from __future__ import annotations

import pytest
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters

from dharma_bridge.core.commands import Command
from dharma_bridge.utils.avoidance import (
    PARAMETER,
    RemoteAvoidance,
    read_request,
    read_value,
    set_judged,
    set_request,
)

NEEDS_ON = 'remote_avoidance needs args.on (true or false)'


class Commands:
    def __init__(self):
        self.finished, self.chains = [], []

    def finish(self, cid, ok, msg, data=None):
        self.finished.append((cid, ok, msg, data))

    def chain(self, cid, steps, now, data=None, done=None, timeout=None):
        self.chains.append((cid, steps, data, done))


class Clients:
    def __init__(self, ready=True):
        self.ready, self.calls = ready, []

    def call(self, srv_type, name, request, timeout, now):
        if not self.ready:
            return None
        self.calls.append((srv_type, name, request.parameters[0].value.bool_value))
        return object()


class Log:
    def __init__(self):
        self.records = []

    def info(self, message, **fields):
        self.records.append(('info', message, fields))

    def warning(self, message, **fields):
        self.records.append(('warning', message, fields))


def got(*values) -> GetParameters.Response:
    return GetParameters.Response(
        values=[ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v) for v in values]
    )


def result(ok: bool = True, reason: str = '') -> SetParameters.Response:
    return SetParameters.Response(results=[SetParametersResult(successful=ok, reason=reason)])


@pytest.fixture
def switch():
    commands, clients, log = Commands(), Clients(), Log()
    avoidance = RemoteAvoidance(commands, clients, log, 'control_mux_node', 2.0)
    return avoidance, commands, clients, log


def run(avoidance, commands, on, current, answer=None):
    """Run remote_avoidance {on} against a mux holding current; answer None: no answer yet."""
    avoidance.handlers()['remote_avoidance'](Command(1, 'remote_avoidance', {'on': on}), 0.0)
    _, (read, write), data, done = commands.chains[-1]
    assert read.judge(got(current)) == (True, '') and data == {'on': on}
    if answer is not None:
        ok, _ = write.judge(answer)
        done(ok, answer)
    return write, done


def test_read_request():
    assert read_request().names == [PARAMETER] == ['field.in_remote']


@pytest.mark.parametrize('on', [True, False])
def test_set_request(on):
    (parameter,) = set_request(on).parameters
    assert parameter.name == 'field.in_remote'
    assert parameter.value.type == ParameterType.PARAMETER_BOOL
    assert parameter.value.bool_value is on


def test_read_value():
    assert read_value(got(True)) is True and read_value(got(False)) is False
    assert read_value(GetParameters.Response()) is None  # not declared: no value
    assert read_value(got(True, False)) is None
    number = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=1)
    assert read_value(GetParameters.Response(values=[number])) is None


def test_set_judged():
    assert set_judged(result(), on=False) == (True, 'remote obstacle avoidance off')
    assert set_judged(result(), on=True) == (True, 'remote obstacle avoidance on')
    assert set_judged(result(False, 'locked'), on=False) == (False, 'locked')
    assert set_judged(SetParameters.Response(), on=False) == (False, 'unexpected answer')


def test_services_of_the_mux(switch):
    avoidance, *_ = switch
    assert avoidance.get_service == 'control_mux_node/get_parameters'
    assert avoidance.set_service == 'control_mux_node/set_parameters'


@pytest.mark.parametrize('args', [{}, {'on': None}, {'on': 'true'}, {'on': 1}])
def test_refused_without_a_call(switch, args):
    avoidance, commands, *_ = switch
    avoidance.handlers()['remote_avoidance'](Command(4, 'remote_avoidance', args), 0.0)
    assert commands.finished == [(4, False, NEEDS_ON, None)] and commands.chains == []


def test_a_mux_without_the_parameter(switch):
    avoidance, commands, clients, _ = switch
    avoidance.handlers()['remote_avoidance'](Command(5, 'remote_avoidance', {'on': False}), 0.0)
    read = commands.chains[-1][1][0]
    missing = 'control_mux_node has no field.in_remote'
    assert read.judge(GetParameters.Response()) == (False, missing)
    avoidance.restore()
    assert clients.calls == []


def test_a_change_is_logged_and_restored_once(switch):
    avoidance, commands, clients, log = switch
    run(avoidance, commands, False, True, result())
    assert log.records == [('warning', 'remote obstacle avoidance off', {'id': 1})]
    avoidance.restore()
    assert clients.calls == [(SetParameters, 'control_mux_node/set_parameters', True)]
    assert log.records[-1] == ('info', 'remote obstacle avoidance restored', {'on': True})
    avoidance.restore()
    assert len(clients.calls) == 1


def test_the_first_value_is_kept(switch):
    avoidance, commands, clients, log = switch
    run(avoidance, commands, True, False, result())
    assert log.records == [('info', 'remote obstacle avoidance on', {'id': 1})]
    run(avoidance, commands, False, True, result())
    run(avoidance, commands, True, False, result())
    avoidance.restore()
    assert [c[2] for c in clients.calls] == [False]


def test_no_change_no_restore(switch):
    avoidance, commands, clients, _ = switch
    run(avoidance, commands, True, True, result())
    avoidance.restore()
    assert clients.calls == []


def test_a_refused_change_is_not_restored(switch):
    avoidance, commands, clients, log = switch
    run(avoidance, commands, False, True, result(False, 'locked'))
    avoidance.restore()
    assert clients.calls == [] and log.records == []


def test_a_refusal_keeps_another_change(switch):
    avoidance, commands, clients, _ = switch
    _, done = run(avoidance, commands, False, True)  # in flight
    run(avoidance, commands, False, True, result(False, 'locked'))
    done(True, result())
    avoidance.restore()
    assert [c[2] for c in clients.calls] == [True]


@pytest.mark.parametrize('unanswered', [True, False])
def test_a_change_without_an_answer_is_restored(switch, unanswered):
    """No answer in time, or the session ended while the set was on its way: it may be off."""
    avoidance, commands, clients, _ = switch
    _, done = run(avoidance, commands, False, True)
    if unanswered:
        done(False, None)
    avoidance.restore()
    assert [c[2] for c in clients.calls] == [True]


def test_restore_without_the_mux_is_logged(switch):
    avoidance, commands, clients, log = switch
    run(avoidance, commands, False, True, result())
    clients.ready = False
    avoidance.restore()
    reason = 'control_mux_node/set_parameters is not available'
    assert log.records[-1] == (
        'warning',
        'remote obstacle avoidance not restored',
        {'on': True, 'reason': reason},
    )
    clients.ready = True
    avoidance.restore()
    assert clients.calls == []
