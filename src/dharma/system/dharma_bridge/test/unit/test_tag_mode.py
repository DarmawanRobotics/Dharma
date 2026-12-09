"""tag_localization: tags localize on every sight (auto) or only on localize (manual)."""

from __future__ import annotations

from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters

from dharma_bridge.utils.field_size import read_tuning, write_tuning
from dharma_bridge.utils.tag_mode import (
    TagMode,
    mode_message,
    mode_refusal,
    read_mode,
    read_request,
    set_judged,
    set_request,
    tuned,
)

SECTION = '/**/localization_node'


def flags(*values) -> GetParameters.Response:
    answer = GetParameters.Response()
    answer.values = [
        ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v) for v in values
    ]
    return answer


def test_refusals():
    assert mode_refusal({}) is None  # reads the mode
    assert mode_refusal({'mode': 'auto'}) is None and mode_refusal({'mode': 'manual'}) is None
    assert 'auto' in mode_refusal({'mode': 'sometimes'})
    assert 'takes' in mode_refusal({'mode': 'auto', 'extra': 1})
    assert 'takes' in mode_refusal({'auto': True})


def test_the_mode_is_both_switches_of_localization():
    assert list(read_request().names) == ['tag.auto_localize', 'tag.auto_correct']
    for mode, value in (('auto', True), ('manual', False)):
        params = set_request(mode).parameters
        assert [p.name for p in params] == ['tag.auto_localize', 'tag.auto_correct']
        assert all(p.value.type == ParameterType.PARAMETER_BOOL for p in params)
        assert all(p.value.bool_value is value for p in params)
    assert read_mode(flags(True, True)) == 'auto'
    assert read_mode(flags(False, False)) == 'manual'
    assert read_mode(flags(True, False)) == 'mixed'
    assert read_mode(flags(True)) is None
    assert 'only on localize' in mode_message('manual')


def test_set_judged():
    answer = SetParameters.Response()
    answer.results = [SetParametersResult(successful=True), SetParametersResult(successful=True)]
    assert set_judged(answer) == (True, 'tag localization set')
    answer.results = [SetParametersResult(successful=False, reason='read-only')]
    assert set_judged(answer) == (False, 'read-only')


def test_the_tuning_file_keeps_the_mode_and_the_rest(tmp_path):
    path = str(tmp_path / 'tuning.yaml')
    other = {
        '/**/control_mux_node': {'ros__parameters': {'field': {'margin': 0.0}}},
        SECTION: {'ros__parameters': {'tag': {'max_distance_m': 2.5}, 'tag.auto_correct': True}},
    }
    write_tuning(path, tuned(other, SECTION, 'manual'))
    data = read_tuning(path)
    assert data['/**/control_mux_node'] == other['/**/control_mux_node']
    assert data[SECTION]['ros__parameters'] == {
        'tag': {'max_distance_m': 2.5, 'auto_localize': False, 'auto_correct': False}
    }  # the dotted spelling is gone
    write_tuning(path, tuned(read_tuning(path), SECTION, 'auto'))
    assert read_tuning(path)[SECTION]['ros__parameters']['tag']['auto_correct'] is True


def test_set_keeps_the_mode_and_answers_it(tmp_path):
    commands = Commands()
    mode = TagMode(commands, Log(), Cfg(str(tmp_path / 'tuning.yaml')))
    mode.handlers()['tag_localization'](Command(1, {'mode': 'manual'}), 0.0)
    (step,), data = commands.chains[1]
    assert step.name == 'localization_node/set_parameters'
    answer = SetParameters.Response()
    answer.results = [SetParametersResult(successful=True)] * 2
    ok, message = step.judge(answer)
    assert ok and 'manual' in message and data == {'mode': 'manual', 'saved': True}
    tag = read_tuning(mode.tuning_file)[SECTION]['ros__parameters']['tag']
    assert tag == {'auto_localize': False, 'auto_correct': False}
    mode.handlers()['tag_localization'](Command(2, {}), 0.0)
    (step,), data = commands.chains[2]
    assert step.name == 'localization_node/get_parameters'
    assert step.judge(flags(False, False))[0] and data == {'mode': 'manual'}
    mode.handlers()['tag_localization'](Command(3, {'mode': 'on'}), 0.0)
    assert commands.finished[3][0] is False


class Command:
    def __init__(self, cid, args):
        self.id, self.args = cid, args


class Commands:
    def __init__(self):
        self.chains, self.finished = {}, {}

    def chain(self, cid, steps, now, data=None):
        self.chains[cid] = (steps, data)

    def finish(self, cid, ok, message):
        self.finished[cid] = (ok, message)


class Log:
    def error(self, message, **kw):
        pass

    def warning(self, message, **kw):
        pass


class Cfg:
    def __init__(self, tuning_file):
        self.tuning_file = tuning_file
