"""Typed configuration: dataclass fields carry their parameter spec (doc, unit, range, live)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Iterable, Union

# a fixed tuple, or a function asked each time (the names of a registry that plugins extend)
Choices = Union[tuple, Callable[[], Iterable], None]

SPEC_KEY = 'dharma_spec'
NESTED_KEY = 'dharma_nested'
DERIVED_KEY = 'dharma_derived'


@dataclass(frozen=True)
class Spec:
    """How a configuration value is documented and validated."""

    doc: str = ''
    unit: str = ''
    min: float | None = None
    max: float | None = None
    allowed: Choices = None
    live: bool = True

    @property
    def choices(self) -> tuple | None:
        """Return the allowed values (None: any value)."""
        if callable(self.allowed):
            return tuple(self.allowed()) or None
        return self.allowed

    def describe(self) -> str:
        """Return a one-line description for parameter descriptors and docs."""
        text = self.doc
        if self.unit:
            text = f'{text} [{self.unit}]' if text else f'[{self.unit}]'
        choices = self.choices
        if choices:
            text = f'{text} ({" | ".join(_choice(c) for c in choices)})'.strip()
        return text


def param(
    default: Any,
    *,
    doc: str = '',
    unit: str = '',
    min: float | None = None,
    max: float | None = None,
    choices: Choices = None,
    live: bool = True,
):
    """Declare a configuration field with its default and spec (choices: values or a function)."""
    if isinstance(default, list):
        default = tuple(default)
    if not callable(choices):
        choices = tuple(choices) if choices else None
    spec = Spec(doc, unit, min, max, choices, live)
    return field(default=default, metadata={SPEC_KEY: spec})


def nested(cls: type):
    """Declare a nested configuration section (parameters prefixed with the field name)."""
    return field(default_factory=cls, metadata={NESTED_KEY: True})


def derived(default: Any):
    """Declare a field no parameter sets: code fills it from other fields (no entry, no docs)."""
    if isinstance(default, list):
        default = tuple(default)
    return field(default=default, metadata={DERIVED_KEY: True})


def _choice(value: Any) -> str:
    # an empty string is typeset "" so that the (a | b) list of a description stays readable
    return '""' if value == '' else str(value)
