"""Taps and clicks: mouse events of the curses screen and the areas of a row they hit."""

from __future__ import annotations

import contextlib
import curses
from dataclasses import dataclass

CLICK = curses.BUTTON1_PRESSED | curses.BUTTON1_CLICKED
WHEEL_UP = getattr(curses, 'BUTTON4_PRESSED', 0)
WHEEL_DOWN = getattr(curses, 'BUTTON5_PRESSED', 0)


@dataclass(frozen=True)
class Hit:
    """A part of one row that does something when tapped."""

    y: int
    x0: int
    x1: int
    action: str


@dataclass(frozen=True)
class Tap:
    """One mouse event: where, and whether it was a tap or the wheel (-1 up, +1 down)."""

    y: int
    x: int
    tap: bool
    wheel: int = 0


def enable() -> None:
    """Report taps, clicks and the wheel as KEY_MOUSE, at once (no click interval)."""
    with contextlib.suppress(curses.error):
        curses.mousemask(CLICK | WHEEL_UP | WHEEL_DOWN)
        curses.mouseinterval(0)


def read() -> Tap | None:
    """Return the event behind the KEY_MOUSE just read, None when unreadable or not a tap."""
    try:
        _, x, y, _, state = curses.getmouse()
    except curses.error:
        return None
    wheel = -1 if state & WHEEL_UP else 1 if WHEEL_DOWN and state & WHEEL_DOWN else 0
    tap = bool(state & CLICK)
    return Tap(y, x, tap, wheel) if tap or wheel else None


def hit(hits: list[Hit], y: int, x: int) -> str | None:
    """Return the action of the area at y, x, None for none."""
    for area in hits:
        if area.y == y and area.x0 <= x < area.x1:
            return area.action
    return None


def bar(canvas, bottom: int, labels, style: str = 'bar') -> tuple[list[Hit], int]:
    """Draw '[label]' buttons in rows as wide as the screen, the last at bottom; (areas, rows)."""
    width = canvas.size[1] - 2
    rows, row, used = [], [], 0
    for label, action in labels:
        size = len(label) + 2
        if row and used + size > width:
            rows.append(row)
            row, used = [], 0
        row.append((label, action))
        used += size + 1
    rows.append(row)
    hits = []
    for i, row in enumerate(rows):
        y, x = bottom - len(rows) + 1 + i, 1
        canvas.put(y, 0, ' ' * (width + 2), style)
        for label, action in row:
            text = f'[{label}]'
            canvas.put(y, x, text, style, bold=True)
            hits.append(Hit(y, x, x + len(text), action))
            x += len(text) + 1
    return hits, len(rows)
