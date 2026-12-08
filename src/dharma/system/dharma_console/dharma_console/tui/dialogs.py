"""Modal dialogs: text input, a choice list, a question with buttons, a text viewer."""

from __future__ import annotations

import curses
import textwrap

from dharma_console.tui import mouse
from dharma_console.tui.canvas import KEY_BACK, KEY_ENTER, KEY_ESC, KEY_TAB, Canvas, clip


def _frame(canvas: Canvas, height: int, width: int, title: str) -> tuple[int, int, int, int]:
    if canvas.backdrop is not None:
        canvas.backdrop()
    rows, cols = canvas.size
    width, height = min(width, cols - 2), min(height, rows - 2)
    y, x = max((rows - height) // 2, 0), max((cols - width) // 2, 0)
    canvas.box(y, x, height, width, 'box', title)
    return y, x, height, width


def tapped(key, hits: list[mouse.Hit]) -> tuple[str | None, int]:
    """Return (the action tapped, the wheel step) of a KEY_MOUSE key; (None, 0) otherwise."""
    if key != curses.KEY_MOUSE:
        return None, 0
    tap = mouse.read()
    if tap is None:
        return None, 0
    return (mouse.hit(hits, tap.y, tap.x) if tap.tap else None), tap.wheel


def wrap(lines: list[str], width: int) -> list[str]:
    """Wrap every line to width, keeping empty lines."""
    out = []
    for line in lines:
        out += textwrap.wrap(line, max(width, 10), subsequent_indent='  ') or ['']
    return out


def message(canvas: Canvas, title: str, lines: list[str]) -> None:
    """Show text until Enter or Esc; long text scrolls."""
    rows, cols = canvas.size
    width = min(max([len(t) for t in lines] + [len(title) + 6, 30]) + 6, cols - 4)
    body = wrap(lines, width - 4)
    top = 0
    while True:
        height = min(len(body) + 4, rows - 2)
        y, x, height, width = _frame(canvas, height, width, title)
        view = height - 4
        for i, text in enumerate(body[top : top + view]):
            canvas.put(y + 1 + i, x + 2, clip(text, width - 4))
        hits = [mouse.Hit(y + height - 2, x + 2, x + 9, 'close')]
        canvas.put(y + height - 2, x + 2, '[Close]', 'select')
        if len(body) > view:
            canvas.put(y + height - 2, x + 10, ' up/down scroll', 'tag')
        key = canvas.win.getch()
        action, wheel = tapped(key, hits)
        if action or key in KEY_ENTER or key in (KEY_ESC, ord('q')):
            return
        if (key == curses.KEY_DOWN or wheel > 0) and top + view < len(body):
            top += 1
        elif (key == curses.KEY_UP or wheel < 0) and top > 0:
            top -= 1


def ask(canvas: Canvas, title: str, lines: list[str], buttons: tuple[str, ...]) -> int | None:
    """Return the chosen button index, None on Esc."""
    choice = 0
    while True:
        cols = canvas.size[1]
        width = min(
            max([len(t) for t in lines] + [sum(len(b) + 4 for b in buttons)]) + 6, cols - 4
        )
        body = wrap(lines, width - 4)
        y, x, height, width = _frame(canvas, len(body) + 5, width, title)
        for i, text in enumerate(body[: height - 5]):
            canvas.put(y + 1 + i, x + 2, clip(text, width - 4))
        col, hits = x + 2, []
        for i, label in enumerate(buttons):
            style = 'select' if i == choice else 'box'
            canvas.put(y + height - 2, col, f'< {label} >', style)
            hits.append(mouse.Hit(y + height - 2, col, col + len(label) + 4, str(i)))
            col += len(label) + 5
        key = canvas.win.getch()
        action, _ = tapped(key, hits)
        if action is not None:
            return int(action)
        if key in KEY_ENTER:
            return choice
        if key == KEY_ESC:
            return None
        if key in (curses.KEY_LEFT, curses.KEY_RIGHT, KEY_TAB):
            step = -1 if key == curses.KEY_LEFT else 1
            choice = (choice + step) % len(buttons)
        for i, label in enumerate(buttons):
            if key in (ord(label[0].lower()), ord(label[0].upper())):
                return i


def choose(canvas: Canvas, title: str, choices: list[str], current: int = 0) -> int | None:
    """Return the chosen index of a list, None on Esc."""
    cursor = max(current, 0)
    while True:
        rows, _ = canvas.size
        height = min(len(choices) + 4, rows - 2)
        width = max([len(c) for c in choices] + [len(title) + 6]) + 10
        y, x, height, width = _frame(canvas, height, width, title)
        view = height - 4
        top = min(max(cursor - view + 1, 0), max(len(choices) - view, 0))
        hits = [mouse.Hit(y + height - 2, x + 2, x + 10, 'cancel')]
        for i, label in enumerate(choices[top : top + view]):
            index = top + i
            mark = '(X)' if index == current else '( )'
            style = 'select' if index == cursor else 'box'
            canvas.put(
                y + 1 + i, x + 2, clip(f'{mark} {label}', width - 4).ljust(width - 4), style
            )
            hits.append(mouse.Hit(y + 1 + i, x + 2, x + width - 2, str(index)))
        canvas.put(y + height - 2, x + 2, '[Cancel]', 'select')
        canvas.put(y + height - 2, x + 11, ' tap or <Enter> chooses', 'tag')
        key = canvas.win.getch()
        action, wheel = tapped(key, hits)
        if action == 'cancel' or key == KEY_ESC:
            return None
        if action is not None:
            return int(action)
        if key in KEY_ENTER or key == ord(' '):
            return cursor
        if key == curses.KEY_DOWN or wheel > 0:
            cursor = min(cursor + 1, len(choices) - 1)
        elif key == curses.KEY_UP or wheel < 0:
            cursor = max(cursor - 1, 0)


def text_input(canvas: Canvas, title: str, lines: list[str], initial: str) -> str | None:
    """Edit one line of text; return it on Enter, None on Esc."""
    text, pos = initial, len(initial)
    curses.curs_set(1)
    try:
        while True:
            _, cols = canvas.size
            width = min(max([len(t) for t in lines] + [len(initial) + 6, 50]) + 6, cols - 4)
            body = wrap(lines, width - 4)
            y, x, height, width = _frame(canvas, len(body) + 6, width, title)
            for i, line in enumerate(body[: height - 6]):
                canvas.put(y + 1 + i, x + 2, clip(line, width - 4), 'box')
            field = width - 4
            start = max(pos - field + 1, 0)
            row = y + height - 3
            canvas.put(row, x + 2, text[start : start + field].ljust(field), 'select')
            hits = [
                mouse.Hit(y + height - 2, x + 2, x + 6, 'ok'),
                mouse.Hit(y + height - 2, x + 7, x + 15, 'cancel'),
            ]
            canvas.put(y + height - 2, x + 2, '[OK] [Cancel]', 'select')
            canvas.win.move(row, x + 2 + pos - start)
            try:
                key = canvas.win.get_wch()
            except curses.error:  # no key within the screen's refresh timeout
                continue
            action, _ = tapped(key, hits)
            if action == 'ok' or key in ('\n', '\r') or key in KEY_ENTER:
                return text
            if action == 'cancel' or key in ('\x1b', KEY_ESC):
                return None
            text, pos = _edit(text, pos, key)
    finally:
        curses.curs_set(0)


def _edit(text: str, pos: int, key) -> tuple[str, int]:
    if key in KEY_BACK or key in ('\x7f', '\x08'):
        return (text[: pos - 1] + text[pos:], pos - 1) if pos > 0 else (text, pos)
    if key == curses.KEY_DC:
        return text[:pos] + text[pos + 1 :], pos
    moves = {
        curses.KEY_LEFT: max(pos - 1, 0),
        curses.KEY_RIGHT: min(pos + 1, len(text)),
        curses.KEY_HOME: 0,
        curses.KEY_END: len(text),
    }
    if key in moves:
        return text, moves[key]
    if isinstance(key, str) and key.isprintable():
        return text[:pos] + key + text[pos:], pos + len(key)
    return text, pos
