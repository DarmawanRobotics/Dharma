"""Bind configuration dataclasses to ROS parameters: declared with descriptors, validated live."""

from __future__ import annotations

from typing import Any, Generic, TypeVar

from rcl_interfaces.msg import (
    FloatingPointRange,
    IntegerRange,
    ParameterDescriptor,
    ParameterType,
    SetParametersResult,
)
from rclpy.exceptions import ParameterUninitializedException
from rclpy.parameter import Parameter

from dharma_utils.config import ConfigError, Entry, build, entries

T = TypeVar('T')

_SCALAR_TYPES = {
    bool: ParameterType.PARAMETER_BOOL,
    int: ParameterType.PARAMETER_INTEGER,
    float: ParameterType.PARAMETER_DOUBLE,
    str: ParameterType.PARAMETER_STRING,
}
_ARRAY_TYPES = {
    bool: Parameter.Type.BOOL_ARRAY,
    int: Parameter.Type.INTEGER_ARRAY,
    float: Parameter.Type.DOUBLE_ARRAY,
    str: Parameter.Type.STRING_ARRAY,
}


class LiveConfig(Generic[T]):
    """The current value of a configuration section; attribute access reads the value."""

    def __init__(self, cls: type, prefix: str, value: T):
        self._cls, self._prefix, self._value = cls, prefix, value
        self._callbacks: list = []

    @property
    def value(self) -> T:
        """The configuration as it is now."""
        return self._value

    def on_change(self, callback):
        """Call callback(old, new) after every accepted change."""
        self._callbacks.append(callback)

    def __getattr__(self, name: str) -> Any:
        if name.startswith('_'):
            raise AttributeError(name)
        return getattr(self._value, name)

    def _set(self, value: T):
        old, self._value = self._value, value
        for callback in self._callbacks:
            callback(old, value)


class ParamBinder:
    """Declares configuration sections on a node and keeps them in sync with parameter sets."""

    def __init__(self, node):
        self.node = node
        self.sections: list[tuple[LiveConfig, list[Entry]]] = []
        node.add_on_set_parameters_callback(self._on_set)

    def declare(self, cls: type, prefix: str = '') -> LiveConfig:
        """Declare every field of cls as a parameter; raise ConfigError on invalid values."""
        items = entries(cls, prefix)
        values = {e.name: self._declare(e) for e in items}
        config = LiveConfig(cls, prefix, build(cls, values, prefix))
        self.sections.append((config, items))
        return config

    def names(self) -> set[str]:
        """Return every declared parameter name."""
        return {e.name for _, items in self.sections for e in items}

    def _declare(self, entry: Entry) -> Any:
        descriptor = ParameterDescriptor(
            name=entry.name,
            description=entry.spec.describe(),
            read_only=not entry.spec.live,
        )
        if entry.kind is tuple:
            descriptor.type = _ARRAY_TYPES[entry.item].value
            default = list(entry.default) if entry.default else _ARRAY_TYPES[entry.item]
        else:
            descriptor.type = _SCALAR_TYPES[entry.kind]
            default = entry.default
            _add_range(descriptor, entry)
        if entry.kind is float or entry.item is float:
            descriptor.dynamic_typing = True
        param = self.node.declare_parameter(entry.name, default, descriptor)
        try:
            value = param.value
        except ParameterUninitializedException:
            return entry.default
        return entry.default if value is None else value

    def _on_set(self, params) -> SetParametersResult:
        changed = {p.name: p.value for p in params}
        for config, items in self.sections:
            names = {e.name for e in items}
            if not names & changed.keys():
                continue
            frozen = [e.name for e in items if e.name in changed and not e.spec.live]
            if frozen:
                return SetParametersResult(successful=False, reason=f'read-only: {frozen}')
            values = {e.name: self._current(e) for e in items}
            values.update({k: v for k, v in changed.items() if k in names})
            try:
                config._set(build(config._cls, values, config._prefix))
            except ConfigError as error:
                return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _current(self, entry: Entry) -> Any:
        try:
            value = self.node.get_parameter(entry.name).value
        except ParameterUninitializedException:
            return entry.default
        return entry.default if value is None else value


def _add_range(descriptor: ParameterDescriptor, entry: Entry):
    spec = entry.spec
    if spec.min is None or spec.max is None:
        return
    if entry.kind is float:
        descriptor.floating_point_range = [
            FloatingPointRange(from_value=float(spec.min), to_value=float(spec.max), step=0.0)
        ]
    elif entry.kind is int:
        descriptor.integer_range = [
            IntegerRange(from_value=int(spec.min), to_value=int(spec.max), step=1)
        ]
