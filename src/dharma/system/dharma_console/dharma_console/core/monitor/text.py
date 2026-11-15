"""Panel lines with a severity, number formatting and message enum names."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

SEVERITY = ('dim', 'info', 'ok', 'warn', 'error')


@dataclass(frozen=True)
class Line:
    """One panel line and its severity (dim, info, ok, warn, error)."""

    text: str
    level: str = 'info'


@dataclass(frozen=True)
class PanelView:
    """A titled block of lines; note is shown in the title (age, no data)."""

    title: str
    lines: tuple[Line, ...]
    note: str = ''

    @property
    def level(self) -> str:
        """Return the worst severity of the lines."""
        return worst(line.level for line in self.lines)

    @property
    def summary(self) -> str:
        """Return the overview line: the worst problem (and how many more), else the first two."""
        problems = [line for line in self.lines if line.level in ('warn', 'error')]
        if problems:
            top = max(problems, key=lambda line: SEVERITY.index(line.level))
            more = f'  (+{len(problems) - 1} more)' if len(problems) > 1 else ''
            return top.text + more
        shown = [line for line in self.lines if line.level != 'dim'] or list(self.lines)
        return ', '.join(line.text for line in shown[:2])


def worst(levels) -> str:
    """Return the most severe level, 'info' for none."""
    return max(levels, key=SEVERITY.index, default='info')


def fmt(value: Any, digits: int = 2) -> str:
    """Return a number with a fixed number of decimals ('inf' and '-' kept readable)."""
    if value is None:
        return '-'
    if isinstance(value, float) and math.isinf(value):
        return 'inf'
    if isinstance(value, float) and math.isnan(value):
        return '-'
    return f'{value:.{digits}f}' if isinstance(value, float) else str(value)


def degrees(radians: float) -> str:
    """Return an angle in radians as degrees with one decimal."""
    return fmt(math.degrees(radians), 1) if math.isfinite(radians) else fmt(radians)


def constants(cls: type) -> dict[str, int]:
    """Return the integer constants of a message class (rosidl keeps them on the metaclass)."""
    names = {n for n in (*dir(type(cls)), *dir(cls)) if n.isupper() and not n.startswith('_')}
    out = {}
    for name in names:
        value = getattr(cls, name, None)
        if isinstance(value, int) and not isinstance(value, bool):
            out[name] = value
    return out


def enum_label(msg: Any, field: str, value: int) -> str:
    """Return the constant name of a field's value (FIELD_ prefixed constants first)."""
    found = constants(type(msg))
    prefix = f'{field.upper()}_'
    prefixed = {n[len(prefix) :]: v for n, v in found.items() if n.startswith(prefix)}
    others = tuple(f'{f.upper()}_' for f in field_names(msg) if f != field)
    pool = prefixed or {n: v for n, v in found.items() if not others or not n.startswith(others)}
    names = sorted(n for n, v in pool.items() if v == value)
    return names[0] if names else str(value)


def field_names(msg: Any) -> list[str]:
    """Return the field names of a ROS message (or of any object with attributes)."""
    getter = getattr(msg, 'get_fields_and_field_types', None)
    if callable(getter):
        return list(getter())
    return [n for n in vars(msg) if not n.startswith('_')] if hasattr(msg, '__dict__') else []
