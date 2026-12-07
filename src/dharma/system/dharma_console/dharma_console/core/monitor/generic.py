"""Lines of diagnostics and of any other message, field by field."""

from __future__ import annotations

import json
from typing import Any

from dharma_console.core.monitor.text import Line, constants, enum_label, field_names, fmt

DIAG_LEVELS = {0: 'ok', 1: 'warn', 2: 'error', 3: 'warn'}
LEVELS = ('ok', 'warn', 'error', 'info', 'dim')
MAX_ITEMS = 6


def diagnostic_level(status: Any) -> int:
    """Return a DiagnosticStatus level as an int (it is a byte in ROS 2)."""
    level = status.level
    if isinstance(level, (bytes, bytearray)):
        return level[0] if level else 0
    return int(level)


def diagnostics(msg: Any) -> list[Line]:
    """One line per checked item of a DiagnosticArray, problems first."""
    items = []
    for status in msg.status:
        level = DIAG_LEVELS.get(diagnostic_level(status), 'warn')
        name = str(status.name).split(': ', 1)[-1]
        items.append(Line(str(status.message) or name, level))
    rank = {'error': 0, 'warn': 1, 'ok': 2}
    return sorted(items, key=lambda line: rank.get(line.level, 3))


def generic(msg: Any, prefix: str = '') -> list[Line]:
    """Return 'field: value' lines of any message; nested messages are flattened."""
    names = field_names(msg)
    if names == ['data'] and isinstance(msg.data, str):
        parsed = _json(msg.data)
        if isinstance(parsed, dict):
            level = parsed.pop('level', None)  # a status may carry its own severity
            lines = json_lines(parsed)
            if level in LEVELS:
                lines = [Line(line.text, level) for line in lines]
            return lines
    lines = []
    enums = _enum_fields(msg)
    for name in names:
        if name == 'header':
            continue
        value = getattr(msg, name)
        label = f'{prefix}{name}'
        if field_names(value) and not isinstance(value, (str, bytes)):
            lines += generic(value, f'{label}.')
        else:
            text = _value(msg, name, value, name in enums)
            lines.append(Line(f'{label}: {text}'))
    return lines


def json_lines(data: dict, prefix: str = '') -> list[Line]:
    """Return 'key: value' lines of a JSON object (a std_msgs/String status)."""
    lines = []
    for key, value in data.items():
        if isinstance(value, dict):
            lines += json_lines(value, f'{prefix}{key}.')
        elif isinstance(value, list):
            shown = ', '.join(str(v) for v in value[:MAX_ITEMS])
            more = ', ...' if len(value) > MAX_ITEMS else ''
            lines.append(Line(f'{prefix}{key}: [{shown}{more}]'))
        else:
            lines.append(Line(f'{prefix}{key}: {fmt(value)}'))
    return lines


def _json(text: str) -> Any:
    try:
        return json.loads(text)
    except ValueError:
        return None


def _enum_fields(msg: Any) -> set[str]:
    """Return the small integer fields of a message with constants (its enums)."""
    getter = getattr(msg, 'get_fields_and_field_types', None)
    if not callable(getter) or not constants(type(msg)):
        return set()
    return {n for n, t in getter().items() if t in ('uint8', 'int8', 'octet', 'byte')}


def _value(msg: Any, name: str, value: Any, enum: bool) -> str:
    if isinstance(value, bool):
        return 'yes' if value else 'no'
    if isinstance(value, int) and enum:
        return enum_label(msg, name, value)
    if isinstance(value, (list, tuple)) or hasattr(value, 'tolist'):
        items = list(value.tolist() if hasattr(value, 'tolist') else value)
        shown = ', '.join(_value(msg, name, v, False) for v in items[:MAX_ITEMS])
        return f'[{shown}{", ..." if len(items) > MAX_ITEMS else ""}]'
    return fmt(value)
