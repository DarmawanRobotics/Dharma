"""monitor: the live panels in columns, a report file on demand."""

from __future__ import annotations

import curses
import textwrap
import time

from dharma_console.core.monitor.panels import build_panels
from dharma_console.core.monitor.report import report_text, write_report
from dharma_console.core.monitor.system import system_lines
from dharma_console.core.monitor.text import PanelView
from dharma_console.core.product import Product
from dharma_console.tui import dialogs
from dharma_console.tui.canvas import KEY_BACK, KEY_ESC, Canvas, clip

KEYS = '<Tab> menuconfig   <r> report file   up/down scroll   <q> quit'
TITLE_STYLE = {'error': 'error', 'warn': 'warn', 'ok': 'ok'}


def columns(width: int) -> int:
    """Return how many panel columns fit."""
    return 1 if width < 90 else 2 if width < 150 else 3


def place(panels: list[PanelView], width: int, cols: int) -> list[tuple]:
    """Return (panel, x, y, lines) per panel: each into the shortest column."""
    col_width = width // cols
    heights = [0] * cols
    out = []
    for panel in panels:
        lines = []
        for line in panel.lines:
            parts = textwrap.wrap(line.text, max(col_width - 4, 10), subsequent_indent='  ')
            lines += [(part, line.level) for part in parts or ['']]
        col = heights.index(min(heights))
        out.append((panel, col * col_width, heights[col], lines))
        heights[col] += len(lines) + 2
    return out


class MonitorScreen:
    """Panels from a source with received(), logs() and system()."""

    def __init__(self, product: Product, source):
        self.product = product
        self.source = source
        self.offset = 0
        self.status = ''
        self.panels: list[PanelView] = []

    def refresh(self) -> None:
        """Rebuild the panels from the newest data."""
        system = system_lines(self.source.system())
        received, logs = self.source.received(), self.source.logs()
        self.panels = build_panels(self.product, received, system, logs, time.monotonic())

    def draw(self, canvas: Canvas) -> None:
        """Draw the header, the panels and the key line."""
        self.refresh()
        rows, cols = canvas.size
        canvas.clear('dark')
        clock = time.strftime('%H:%M:%S')
        header = f' {self.product.title} monitor   {clock}'
        canvas.put(0, 0, header.ljust(cols), 'bar', bold=True)
        n = columns(cols)
        col_width = cols // n
        body = rows - 2
        placed = place(self.panels, cols, n)
        bottom = max((y + len(lines) + 2 for _, _, y, lines in placed), default=0)
        self.offset = min(self.offset, max(bottom - body, 0))
        for panel, x, y, lines in placed:
            self._panel(canvas, panel, x, y + 1 - self.offset, col_width, lines, body)
        footer = self.status or KEYS
        canvas.put(rows - 1, 0, clip(f' {footer}', cols).ljust(cols), 'bar')

    def _panel(self, canvas, panel, x, y, width, lines, body) -> None:
        if y + len(lines) + 2 <= 1 or y > body:
            return
        title = f'{panel.title} ({panel.note})' if panel.note else panel.title
        canvas.put(y, x, clip(f'-- {title} ', width - 1).ljust(width - 1, '-'), 'panel', bold=True)
        style = TITLE_STYLE.get(panel.level)
        if style:
            canvas.put(y, x, '--', style, bold=True)
        for i, (text, level) in enumerate(lines):
            row = y + 1 + i
            if 1 <= row <= body:
                canvas.put(row, x + 1, clip(text, width - 3), level)

    def handle(self, key: int, canvas: Canvas) -> str | None:
        """Handle a key; return 'quit' to leave."""
        self.status = ''
        if key == curses.KEY_DOWN:
            self.offset += 1
        elif key == curses.KEY_UP:
            self.offset = max(self.offset - 1, 0)
        elif key == curses.KEY_NPAGE:
            self.offset += 10
        elif key == curses.KEY_PPAGE:
            self.offset = max(self.offset - 10, 0)
        elif key == ord('r'):
            self.report(canvas)
        elif key in (ord('q'), KEY_ESC, *KEY_BACK):
            return 'quit'
        return None

    def report(self, canvas: Canvas) -> None:
        """Write the report file and say where it is."""
        canvas.put(canvas.size[0] - 1, 0, ' writing the report ...'.ljust(canvas.size[1]), 'bar')
        canvas.win.refresh()
        self.refresh()
        text = report_text(self.product, self.panels, self.source.logs())
        try:
            path = write_report(self.product.report_dir, self.product.title, text)
        except OSError as error:
            dialogs.message(canvas, 'Report not written', [str(error)])
            return
        lines = ['Saved to:', path, '', 'Send this file (or a screenshot) to whoever debugs it.']
        dialogs.message(canvas, 'Report written', lines)
