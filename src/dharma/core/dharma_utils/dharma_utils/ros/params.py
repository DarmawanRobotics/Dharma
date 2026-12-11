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
from rclpy.parameter import Parameter

from dharma_utils.config import ConfigError, Entry, build, entries
from dharma_utils.ros import compat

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

    def declare(self, cls: type, prefix: str = '', mark=None) -> LiveConfig:
        """Declare every field of cls as a parameter; mark(value) may annotate the built value."""
        items = entries(cls, prefix)
        values = {e.name: self._declare(e) for e in items}
        value = build(cls, values, prefix)
        config = LiveConfig(cls, prefix, value if mark is None else mark(value))
        self.sections.append((config, items))
        return config

    def names(self) -> set[str]:
        """Return every declared parameter name."""
        return {e.name for _, items in self.sections for e in items}

    def _declare(self, entry: Entry) -> Any:
        # Floats accept integers (YAML 1 for 1.0); Foxy has no static typing, so no field.
        descriptor = compat.parameter_descriptor(
            name=entry.name,
            description=entry.spec.describe(),
            read_only=not entry.spec.live,
            dynamic_typing=entry.kind is float or entry.item is float,
        )
        array_type = None
        if entry.kind is tuple and entry.item is float:
            # integers too (YAML 0 for 0.0): dynamically typed, so declared without a type; an
            # empty default is declared unset (rclpy cannot tell the type of an empty list)
            default = list(entry.default) or None
            value = compat.declare_parameter(self.node, entry.name, default, descriptor)
            return entry.default if value is None else value
        if entry.kind is tuple:
            array_type = _ARRAY_TYPES[entry.item]
            descriptor.type = array_type.value
        else:
            descriptor.type = _SCALAR_TYPES[entry.kind]
            _add_range(descriptor, entry)
        value = compat.declare_parameter(
            self.node, entry.name, entry.default, descriptor, array_type
        )
        return entry.default if value is None else value

    def _on_set(self, params) -> SetParametersResult:
        changed = {p.name: p.value for p in params}
        built = []  # every section is built first: a refused set changes none of them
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
                built.append((config, build(config._cls, values, config._prefix)))
            except ConfigError as error:
                return SetParametersResult(successful=False, reason=str(error))
        for config, value in built:
            config._set(value)
        return SetParametersResult(successful=True)

    def _current(self, entry: Entry) -> Any:
        value = compat.parameter_value(self.node, entry.name)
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
