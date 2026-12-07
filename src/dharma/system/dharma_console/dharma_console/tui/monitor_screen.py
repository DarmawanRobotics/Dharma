"""monitor: one line per part of the robot; a tap (or Enter) shows its details."""

from __future__ import annotations

import curses
import textwrap
import time

from dharma_console.core.monitor.panels import build_panels
from dharma_console.core.monitor.report import report_text, write_report
from dharma_console.core.monitor.system import system_lines
from dharma_console.core.monitor.text import PanelView
from dharma_console.core.product import Product
from dharma_console.tui import dialogs, mouse
from dharma_console.tui.canvas import KEY_BACK, KEY_ENTER, KEY_ESC, Canvas, clip

REFRESH_MS = 1000
BADGES = {'error': ('ERR ', 'error'), 'warn': ('WARN', 'warn'), 'ok': (' OK ', 'ok')}
OVERVIEW = (('Details', 'open'), ('Menuconfig', 'switch'), ('Report', 'report'), ('Quit', 'quit'))
DETAIL = (('Back', 'back'), ('Report', 'report'), ('Quit', 'quit'))


def badge(level: str) -> tuple[str, str]:
    """Return the status badge text and its style."""
    return BADGES.get(level, (' -- ', 'dim'))


class MonitorScreen:
    """The overview of every panel, or one panel in detail."""

    refresh_ms = REFRESH_MS

    def __init__(self, product: Product, source):
        self.product = product
        self.source = source  # received(), logs() and system(processes)
        self.panels: list[PanelView] = []
        self.selected = 0
        self.detail: str | None = None  # title of the panel shown in detail
        self.offset = 0
        self.status = ''
        self.hits: list[mouse.Hit] = []
        self.can_switch = True

    def refresh(self, processes: bool = False) -> None:
        """Rebuild the panels; the busiest processes only when they are shown or reported."""
        processes = processes or self.detail == 'System'
        system = system_lines(self.source.system(processes))
        received, logs = self.source.received(), self.source.logs()
        self.panels = build_panels(self.product, received, system, logs, time.monotonic())

    def draw(self, canvas: Canvas) -> None:
        """Draw the header, the overview or the detail, and the buttons."""
        self.refresh()
        rows, cols = canvas.size
        canvas.clear('dark')
        title = self.product.title + (f'  >  {self.detail}' if self.detail else '')
        clock = time.strftime('%H:%M:%S')
        canvas.put(0, 0, clip(f' {title}', cols - 10).ljust(cols), 'bar', bold=True)
        canvas.put(0, cols - len(clock) - 1, clock, 'bar', bold=True)
        if self._panel(self.detail) is None:
            self.detail = None
        labels = DETAIL if self.detail else self._overview_buttons()
        buttons, used = mouse.bar(canvas, rows - 1, labels)
        body = rows - 2 - used
        if self.status:
            canvas.put(rows - 1 - used, 1, clip(self.status, cols - 2), 'dim')
        self.hits = []
        if self.detail:
            self._details(canvas, self._panel(self.detail), body)
        else:
            self._overview(canvas, body)
        self.hits += buttons

    def _overview_buttons(self):
        return [b for b in OVERVIEW if b[1] != 'switch' or self.can_switch]

    def _panel(self, title: str | None) -> PanelView | None:
        return next((p for p in self.panels if p.title == title), None) if title else None

    def _overview(self, canvas: Canvas, body: int) -> None:
        _, cols = canvas.size
        self.selected = min(self.selected, max(len(self.panels) - 1, 0))
        name_width = max((len(p.title) for p in self.panels), default=8) + 2
        top = min(max(self.selected - body + 1, 0), max(len(self.panels) - body, 0))
        for row, index in enumerate(range(top, min(top + body, len(self.panels)))):
            panel, y = self.panels[index], 1 + row
            text, style = badge(panel.level)
            selected = index == self.selected
            line = f' {panel.title.ljust(name_width)}{panel.summary}'
            canvas.put(y, 0, ' ' * cols, 'select' if selected else 'dark')
            canvas.put(y, 1, f'[{text}]', style, bold=True)
            canvas.put(y, 7, clip(line, cols - 8), 'select' if selected else 'info')
            self.hits.append(mouse.Hit(y, 0, cols, f'show:{index}'))

    def _details(self, canvas: Canvas, panel: PanelView, body: int) -> None:
        _, cols = canvas.size
        lines = []
        for line in panel.lines:
            parts = textwrap.wrap(line.text, max(cols - 9, 10), subsequent_indent='  ')
            lines += [(part, line.level, i == 0) for i, part in enumerate(parts or [''])]
        if panel.note:
            lines.insert(0, (panel.note, 'dim', False))
        self.offset = min(self.offset, max(len(lines) - body, 0))
        for row, (text, level, first) in enumerate(lines[self.offset : self.offset + body]):
            y = 1 + row
            if first and level in BADGES:
                label, style = badge(level)
                canvas.put(y, 1, f'[{label}]', style, bold=True)
            canvas.put(y, 8, clip(text, cols - 9), level)
        if len(lines) > body:
            canvas.put(body, cols - 12, f' {self.offset + body}/{len(lines)} ', 'dim')

    def handle(self, key: int, canvas: Canvas) -> str | None:
        """Handle a key; return 'quit' or 'switch' for the app."""
        self.status = ''
        if self.detail:
            moves = {curses.KEY_DOWN: 1, curses.KEY_UP: -1, curses.KEY_NPAGE: 10}
            moves[curses.KEY_PPAGE] = -10
            if key in moves:
                self.offset = max(self.offset + moves[key], 0)
            elif key in (KEY_ESC, curses.KEY_LEFT, *KEY_BACK):
                return self.act('back', canvas)
        elif key in (curses.KEY_DOWN, curses.KEY_UP):
            step = 1 if key == curses.KEY_DOWN else -1
            self.selected = min(max(self.selected + step, 0), max(len(self.panels) - 1, 0))
        elif key in (*KEY_ENTER, curses.KEY_RIGHT):
            return self.act('open', canvas)
        elif key == KEY_ESC:
            return 'quit'
        if key == ord('r'):
            return self.act('report', canvas)
        if key == ord('q'):
            return 'quit'
        return None

    def click(self, tap: mouse.Tap, canvas: Canvas) -> str | None:
        """Handle a tap or the wheel; return 'quit' or 'switch' for the app."""
        if tap.wheel:
            key = curses.KEY_DOWN if tap.wheel > 0 else curses.KEY_UP
            return self.handle(key, canvas)
        action = mouse.hit(self.hits, tap.y, tap.x)
        return self.act(action, canvas) if action else None

    def act(self, action: str, canvas: Canvas) -> str | None:
        """Do a button or row action; return 'quit' or 'switch' for the app."""
        self.status = ''
        if action.startswith('show:'):
            self.selected = int(action.split(':', 1)[1])
            action = 'open'
        if action == 'open' and self.panels:
            self.detail, self.offset = self.panels[self.selected].title, 0
        elif action == 'back':
            self.detail = None
        elif action == 'report':
            self.report(canvas)
        elif action in ('quit', 'switch'):
            return action
        return None

    def report(self, canvas: Canvas) -> None:
        """Write the report file and say where it is."""
        canvas.put(canvas.size[0] - 2, 1, 'writing the report ...', 'dim')
        canvas.win.refresh()
        self.refresh(processes=True)
        text = report_text(self.product, self.panels, self.source.logs())
        try:
            path = write_report(self.product.report_dir, self.product.title, text)
        except OSError as error:
            dialogs.message(canvas, 'Report not written', [str(error)])
            return
        lines = ['Saved to:', path, '', 'Send this file (or a screenshot) to whoever debugs it.']
        dialogs.message(canvas, 'Report written', lines)
