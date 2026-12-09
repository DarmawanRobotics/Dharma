"""field_size: the protective field's sizes in the control mux from the app."""

from __future__ import annotations

import os

from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters

from dharma_bridge.utils.field_size import (
    SIZES,
    FieldSize,
    read_request,
    read_tuning,
    read_values,
    section_of,
    set_judged,
    set_request,
    size_refusal,
    tuned,
    write_tuning,
)


def test_refusals():
    assert size_refusal({}) is None
    assert size_refusal({'margin': 0.05, 'lateral_margin': 0.06}) is None
    assert 'not width' in size_refusal({'width': 0.1})
    assert 'number' in size_refusal({'margin': 'x'})
    assert 'number' in size_refusal({'margin': True})
    assert '0..2.0' in size_refusal({'margin': -0.1})
    assert '0..1.0' in size_refusal({'yaw_margin': 1.5})
    assert size_refusal({'margin': float('nan')}) is not None


def test_requests_name_the_mux_parameters():
    assert list(read_request().names) == [f'field.{n}' for n in SIZES]
    req = set_request({'margin': 0.07, 'lateral_margin': 0.06})
    assert [p.name for p in req.parameters] == ['field.margin', 'field.lateral_margin']
    assert req.parameters[0].value.type == ParameterType.PARAMETER_DOUBLE
    assert req.parameters[0].value.double_value == 0.07


def test_read_values():
    answer = GetParameters.Response()
    answer.values = [
        ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=v)
        for v in (0.07, 0.05, 0.06, 0.15)
    ]
    assert read_values(answer) == {
        'margin': 0.07,
        'remote_margin': 0.05,
        'lateral_margin': 0.06,
        'yaw_margin': 0.15,
    }
    answer.values = answer.values[:2]
    assert read_values(answer) is None


def test_set_judged():
    answer = SetParameters.Response()
    answer.results = [SetParametersResult(successful=True), SetParametersResult(successful=True)]
    assert set_judged(answer) == (True, 'protective field size set')
    answer.results = [SetParametersResult(successful=False, reason='out of range')]
    assert set_judged(answer) == (False, 'out of range')


def test_reset_alone():
    assert size_refusal({'reset': True}) is None
    assert 'alone' in size_refusal({'reset': True, 'margin': 0.1})
    assert 'alone' in size_refusal({'reset': False})


def test_tuning_keeps_the_rest(tmp_path):
    path = str(tmp_path / 'sub' / 'tuning.yaml')
    other = {
        '/**/control_mux_node': {
            'ros__parameters': {'field': {'min_speed': 0.02}, 'field.margin': 0.3}
        },
        '/**/path_follower_node': {'ros__parameters': {'speed': {'cruise': 0.5}}},
    }
    write_tuning(path, other)
    assert oct(os.stat(path).st_mode & 0o777) == '0o644'
    section = section_of('/robot/control_mux_node')
    assert section == '/**/control_mux_node'
    sizes = {'margin': 0.07, 'remote_margin': 0.05, 'lateral_margin': 0.06, 'yaw_margin': 0.15}
    write_tuning(path, tuned(read_tuning(path), section, sizes))
    data = read_tuning(path)
    assert data['/**/path_follower_node'] == other['/**/path_follower_node']
    mux = data[section]['ros__parameters']
    assert mux == {'field': {'min_speed': 0.02, **sizes}}  # the dotted spelling is gone
    write_tuning(path, tuned(read_tuning(path), section, None))
    data = read_tuning(path)
    assert data[section]['ros__parameters'] == {'field': {'min_speed': 0.02}}
    only = {section: {'ros__parameters': {'field': sizes}}}
    write_tuning(path, tuned(only, section, None))  # nothing left: no file
    assert not os.path.exists(path)
    assert sorted(os.listdir(tmp_path / 'sub')) == []  # no temporary file left behind


def test_keep_reports_a_failure(tmp_path):
    log = Log()
    blocked = tmp_path / 'file'
    blocked.write_text('x')
    size = FieldSize(None, None, log, Cfg(str(blocked / 'tuning.yaml')))
    assert size.keep({'margin': 0.1}) is not None
    assert log.errors
    broken = tmp_path / 'broken.yaml'
    broken.write_text('- not\n- a mapping\n')
    size = FieldSize(None, None, log, Cfg(str(broken)))
    assert size.keep({'margin': 0.1}) is not None
    assert broken.read_text() == '- not\n- a mapping\n'  # a broken file is never overwritten


def test_no_restore_at_the_session_end():
    assert not hasattr(FieldSize, 'restore')


class Log:
    def __init__(self):
        self.errors = []

    def error(self, message, **kw):
        self.errors.append(message)

    def warning(self, message, **kw):
        pass


class Cfg:
    def __init__(self, tuning_file):
        self.mux_node, self.tuning_file = 'control_mux_node', tuning_file
