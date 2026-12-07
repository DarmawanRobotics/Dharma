"""Editable options: typed node parameters from config dataclasses, or raw from the files."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import yaml

from dharma_console.core.registry import NodeSpec
from dharma_utils.config import Entry, check, coerce, entries

ROBOT_PREFIX = 'robot.'
KIND_NAMES = {bool: 'bool', int: 'int', float: 'float', str: 'str', tuple: 'list'}


@dataclass(frozen=True)
class Option:
    """One node parameter the menu shows."""

    node: str
    name: str
    kind: str
    default: Any = None
    doc: str = ''
    unit: str = ''
    minimum: float | None = None
    maximum: float | None = None
    choices: tuple = ()
    live: bool = True
    entry: Entry | None = None

    @property
    def key(self) -> str:
        """Return the unique key node:name."""
        return f'{self.node}:{self.name}'

    @property
    def raw(self) -> bool:
        """Return True when no config dataclass describes it."""
        return self.entry is None


def options_for(spec: NodeSpec) -> list[Option]:
    """Return the typed options of a registered node (the robot profile excluded)."""
    out = []
    for cls, prefix in spec.configs:
        for e in entries(cls, prefix):
            if not e.name.startswith(ROBOT_PREFIX):
                out.append(from_entry(spec.name, e))
    return out


def from_entry(node: str, e: Entry) -> Option:
    """Return the option of one config entry."""
    s = e.spec
    choices = tuple(s.choices or ())
    kind = KIND_NAMES[e.kind]
    return Option(node, e.name, kind, e.default, s.doc, s.unit, s.min, s.max, choices, s.live, e)


def raw_option(node: str, name: str, value: Any) -> Option:
    """Return an option known only from a parameter file, typed by its value."""
    return Option(node, name, kind_of(value), None, 'not described by a registered node')


def kind_of(value: Any) -> str:
    """Return the option kind of a value."""
    if isinstance(value, bool):
        return 'bool'
    if isinstance(value, (list, tuple)):
        return 'list'
    return KIND_NAMES.get(type(value), 'str')


def parse_value(option: Option, text: str) -> tuple[Any, str | None]:
    """Return (value, problem) for text typed by the user."""
    text = text.strip()
    if option.kind == 'str':
        value: Any = text
    else:
        try:
            value = _yaml_value(option, text)
        except yaml.YAMLError:
            return text, f'{option.name}: not a valid {option.kind}'
    return validate(option, value)


def validate(option: Option, value: Any) -> tuple[Any, str | None]:
    """Coerce and range-check a value; return (value, problem)."""
    if option.entry is None:
        if option.kind == 'float' and isinstance(value, int) and not isinstance(value, bool):
            value = float(value)
        if option.kind != kind_of(value):
            return value, f'{option.name}: expected {option.kind}'
        return value, None
    value, problem = coerce(option.entry, value)
    return value, problem or check(option.entry, value)


def _yaml_value(option: Option, text: str) -> Any:
    if option.kind == 'list' and not text.startswith('['):
        items = [t.strip() for t in text.split(',')] if text else []
        if option.entry is not None and option.entry.item is str:
            return items
        return [yaml.safe_load(t) if t else '' for t in items]
    return yaml.safe_load(text) if text else ''


def format_value(value: Any) -> str:
    """Return a value as the menu shows it."""
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, (list, tuple)):
        return '[' + ', '.join(format_choice(v) for v in value) + ']'
    if value is None:
        return ''
    return repr(value) if isinstance(value, float) else str(value)


def format_choice(value: Any) -> str:
    """Return a choice or a list item as the menu shows it: the empty string is ""."""
    if value == '':
        return '""'
    return format_value(value)
