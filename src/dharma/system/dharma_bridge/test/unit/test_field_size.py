"""field_size: the protective field's sizes in the control mux from the app."""

from __future__ import annotations

from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters

from dharma_bridge.utils.field_size import (
    SIZES,
    read_request,
    read_values,
    set_judged,
    set_request,
    size_refusal,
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
