"""Drawing on a curses window: named colours, clipped text, boxes and keys."""

from __future__ import annotations

import contextlib
import curses

KEY_ENTER = (10, 13, curses.KEY_ENTER)
KEY_BACK = (curses.KEY_BACKSPACE, 127, 8)
KEY_ESC = 27
KEY_TAB = 9

# name: (foreground, background, fallback attribute without colours)
STYLES = {
    'bg': (curses.COLOR_WHITE, curses.COLOR_BLUE, curses.A_NORMAL),
    'title': (curses.COLOR_YELLOW, curses.COLOR_BLUE, curses.A_BOLD),
    'box': (curses.COLOR_BLACK, curses.COLOR_WHITE, curses.A_NORMAL),
    'select': (curses.COLOR_WHITE, curses.COLOR_BLUE, curses.A_REVERSE),
    'tag': (curses.COLOR_BLUE, curses.COLOR_WHITE, curses.A_DIM),
    'changed': (curses.COLOR_MAGENTA, curses.COLOR_WHITE, curses.A_BOLD),
    'bar': (curses.COLOR_BLACK, curses.COLOR_CYAN, curses.A_REVERSE),
    'panel': (curses.COLOR_CYAN, curses.COLOR_BLACK, curses.A_BOLD),
    'info': (curses.COLOR_WHITE, curses.COLOR_BLACK, curses.A_NORMAL),
    'dim': (curses.COLOR_CYAN, curses.COLOR_BLACK, curses.A_DIM),
    'ok': (curses.COLOR_GREEN, curses.COLOR_BLACK, curses.A_NORMAL),
    'warn': (curses.COLOR_YELLOW, curses.COLOR_BLACK, curses.A_BOLD),
    'error': (curses.COLOR_RED, curses.COLOR_BLACK, curses.A_BOLD),
    'dark': (curses.COLOR_WHITE, curses.COLOR_BLACK, curses.A_NORMAL),
}


class Canvas:
    """A curses window with styles; every write is clipped to the window."""

    def __init__(self, win):
        self.win = win
        self.attrs = {}
        self.backdrop = None  # redraws the screen under a dialog
        colors = curses.has_colors()
        if colors:
            curses.start_color()
        for i, (name, (fg, bg, fallback)) in enumerate(STYLES.items(), start=1):
            if colors and i < curses.COLOR_PAIRS:
                curses.init_pair(i, fg, bg)
                self.attrs[name] = curses.color_pair(i)
            else:
                self.attrs[name] = fallback

    @property
    def size(self) -> tuple[int, int]:
        """Return (rows, columns)."""
        return self.win.getmaxyx()

    def style(self, name: str, bold: bool = False) -> int:
        """Return the curses attribute of a style."""
        return self.attrs.get(name, 0) | (curses.A_BOLD if bold else 0)

    def put(self, y: int, x: int, text: str, style: str = 'box', bold: bool = False) -> None:
        """Write text, clipped to the window (the last cell is never written)."""
        rows, cols = self.size
        if y < 0 or y >= rows or x >= cols:
            return
        if x < 0:
            text, x = text[-x:], 0
        limit = cols - x - (1 if y == rows - 1 else 0)
        if limit <= 0:
            return
        with contextlib.suppress(curses.error):
            self.win.addstr(y, x, text[:limit], self.style(style, bold))

    def fill(self, y: int, x: int, height: int, width: int, style: str) -> None:
        """Paint a rectangle with a style."""
        for row in range(y, y + height):
            self.put(row, x, ' ' * width, style)

    def box(self, y: int, x: int, height: int, width: int, style: str, title: str = '') -> None:
        """Draw a filled box with a border and an optional centred title."""
        self.fill(y, x, height, width, style)
        if height < 2 or width < 2:
            return
        attr = self.style(style)
        rows, cols = self.size
        for row in range(y + 1, y + height - 1):
            self._ch(row, x, curses.ACS_VLINE, attr)
            self._ch(row, x + width - 1, curses.ACS_VLINE, attr)
        for col in range(x + 1, x + width - 1):
            self._ch(y, col, curses.ACS_HLINE, attr)
            self._ch(y + height - 1, col, curses.ACS_HLINE, attr)
        for row, col, ch in (
            (y, x, curses.ACS_ULCORNER),
            (y, x + width - 1, curses.ACS_URCORNER),
            (y + height - 1, x, curses.ACS_LLCORNER),
            (y + height - 1, x + width - 1, curses.ACS_LRCORNER),
        ):
            if not (row == rows - 1 and col == cols - 1):
                self._ch(row, col, ch, attr)
        if title:
            text = f' {title[: max(width - 6, 1)]} '
            self.put(y, x + max((width - len(text)) // 2, 1), text, style, bold=True)

    def _ch(self, y: int, x: int, ch, attr: int) -> None:
        rows, cols = self.size
        if 0 <= y < rows and 0 <= x < cols:
            with contextlib.suppress(curses.error):
                self.win.addch(y, x, ch, attr)

    def clear(self, style: str) -> None:
        """Clear the window in a style."""
        self.win.bkgd(' ', self.style(style))
        self.win.erase()


def clip(text: str, width: int) -> str:
    """Return text cut to width, marking a cut with '..'."""
    if width <= 0:
        return ''
    return text if len(text) <= width else text[: max(width - 2, 0)] + '..'
