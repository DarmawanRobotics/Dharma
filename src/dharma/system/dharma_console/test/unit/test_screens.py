"""The monitor and menuconfig screens on a fake canvas: overview, details, taps and buttons."""

from __future__ import annotations

from types import SimpleNamespace

from console_fixture import FakeEntry, provider, write_files

from dharma_console.core.monitor.system import SystemSnapshot
from dharma_console.core.monitor.text import Line, PanelView
from dharma_console.core.product import Product
from dharma_console.core.session import open_session
from dharma_console.tui import mouse
from dharma_console.tui.canvas import KEY_ESC
from dharma_console.tui.config_screen import ConfigScreen
from dharma_console.tui.monitor_screen import MonitorScreen


class FakeCanvas:
    """A grid of characters with the Canvas drawing calls the screens use."""

    def __init__(self, rows: int = 24, cols: int = 80):
        self.size = (rows, cols)
        self.grid = [[' '] * cols for _ in range(rows)]
        self.backdrop = None
        self.win = SimpleNamespace(refresh=lambda: None, getch=lambda: 10)

    def put(self, y, x, text, style='box', bold=False):
        rows, cols = self.size
        if 0 <= y < rows:
            for i, ch in enumerate(text):
                if 0 <= x + i < cols:
                    self.grid[y][x + i] = ch

    def clear(self, style):
        self.grid = [[' '] * self.size[1] for _ in range(self.size[0])]

    def fill(self, y, x, height, width, style):
        for row in range(y, y + height):
            self.put(row, x, ' ' * width)

    def box(self, y, x, height, width, style, title=''):
        self.fill(y, x, height, width, style)
        self.put(y, x + 2, title)

    def row(self, y: int) -> str:
        return ''.join(self.grid[y])

    def find(self, text: str) -> tuple[int, int]:
        for y, line in enumerate(self.grid):
            x = ''.join(line).find(text)
            if x >= 0:
                return y, x
        raise AssertionError(f'{text!r} not on the screen')


class Source:
    """received(), logs() and system(processes) of a stack with a blocked robot."""

    def __init__(self):
        self.asked = []

    def received(self):
        return {}

    def logs(self):
        return []

    def system(self, processes):
        self.asked.append(processes)
        return SystemSnapshot(50.0, 2.0, 8, (4_000_000, 16_000_000), (), None, 20.0, 60.0, ())


def tap(screen, canvas, text: str):
    y, x = canvas.find(text)
    return screen.click(mouse.Tap(y, x + 1, True), canvas)


def test_the_overview_has_one_line_per_panel_and_buttons():
    canvas, screen = FakeCanvas(), MonitorScreen(Product(title='Demo'), Source())
    screen.draw(canvas)
    assert 'Demo' in canvas.row(0)
    for title in ('Robot', 'Navigation', 'Health', 'System', 'Warnings'):
        canvas.find(title)
    assert 'load 2.00 / 8 cores' in canvas.row(canvas.find('System')[0])
    bar = canvas.row(canvas.size[0] - 1)
    assert all(b in bar for b in ('[Details]', '[Menuconfig]', '[Report]', '[Quit]'))


def test_a_tap_on_a_line_shows_its_details_and_back_returns():
    canvas, source = FakeCanvas(), Source()
    screen = MonitorScreen(Product(title='Demo'), source)
    screen.draw(canvas)
    assert source.asked[-1] is False  # no process scan in the overview
    tap(screen, canvas, 'System')
    screen.draw(canvas)
    assert screen.detail == 'System' and 'Demo  >  System' in canvas.row(0)
    assert source.asked[-1] is True
    assert '[Back]' in canvas.row(canvas.size[0] - 1)
    tap(screen, canvas, '[Back]')
    screen.draw(canvas)
    assert screen.detail is None


def test_keys_open_and_close_the_details():
    canvas, screen = FakeCanvas(), MonitorScreen(Product(), Source())
    screen.draw(canvas)
    screen.handle(10, canvas)  # Enter on the first line
    assert screen.detail == 'Robot'
    screen.handle(KEY_ESC, canvas)
    assert screen.detail is None
    assert screen.handle(ord('q'), canvas) == 'quit'
    assert tap(screen, canvas, '[Menuconfig]') == 'switch'


def test_buttons_wrap_on_a_narrow_screen():
    canvas, screen = FakeCanvas(24, 30), MonitorScreen(Product(), Source())
    screen.draw(canvas)
    assert '[Quit]' in canvas.row(23) and '[Details]' in canvas.row(22)
    assert tap(screen, canvas, '[Quit]') == 'quit'


def test_the_summary_puts_problems_first():
    lines = (Line('Mode: AUTO', 'info'), Line('E-stop: released', 'ok'))
    assert PanelView('Robot', lines).summary == 'Mode: AUTO, E-stop: released'
    bad = (*lines, Line('Field: STOP', 'error'), Line('Not armed', 'warn'))
    assert PanelView('Robot', bad).summary == 'Field: STOP  (+1 more)'


def session(tmp_path):
    files = write_files(tmp_path)
    product = Product(title='Demo', site_file=files['site'], layers=(files['stack'],))
    return open_session(product, lambda pkg: files['share'], [FakeEntry('demo', provider)])


def test_menuconfig_taps_select_then_open_and_toggle(tmp_path):
    canvas, screen = FakeCanvas(30, 100), ConfigScreen(session(tmp_path))
    screen.draw(canvas)
    tap(screen, canvas, 'Navigation')
    tap(screen, canvas, 'Navigation')  # the second tap on a line opens it
    screen.draw(canvas)
    tap(screen, canvas, 'demo_node')
    tap(screen, canvas, 'demo_node')
    screen.draw(canvas)
    assert 'Navigation > demo_node' in canvas.row(1)
    tap(screen, canvas, '[*] enabled')
    screen.draw(canvas)
    assert screen.session.store.changes() == []  # the first tap only selects
    tap(screen, canvas, '[*] enabled')
    changes = screen.session.store.changes()
    assert [(c.option.name, c.new) for c in changes] == [('enabled', False)]
    assert tap(screen, canvas, '[Save]') == 'save'
    assert tap(screen, canvas, '[Monitor]') == 'switch'
