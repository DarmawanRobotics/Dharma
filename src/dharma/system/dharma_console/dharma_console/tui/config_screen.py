"""menuconfig: browse the menu, toggle and edit values, search, show help."""

from __future__ import annotations

import curses
import textwrap

from dharma_console.core.menu import Item, Menu, search
from dharma_console.core.options import format_choice, format_value, parse_value
from dharma_console.core.session import ConfigSession
from dharma_console.tui import dialogs, help_text, mouse
from dharma_console.tui.canvas import KEY_BACK, KEY_ENTER, KEY_ESC, Canvas, clip

HELP = (
    'Tap a line, tap it again (or <Enter>) to open ---> or edit; <Space> toggles [*], '
    '</> finds, <?> explains, <d> default, <s> saves, <Esc> back. Right: where it comes from.'
)
VALUE_WIDTH = 24
BUTTONS = (
    ('Save', 'save'),
    ('Find', 'find'),
    ('Help', 'help'),
    ('Default', 'default'),
    ('Back', 'back'),
    ('Monitor', 'switch'),
    ('Quit', 'quit'),
)


class ConfigScreen:
    """The menu stack with a cursor per level."""

    refresh_ms = -1  # nothing changes between keys

    def __init__(self, session: ConfigSession):
        self.session = session
        self.stack: list[list] = [[session.menu, 0, 0]]
        self.status = ''
        self.hits: list[mouse.Hit] = []
        self.rows: dict[int, int] = {}  # screen row -> item index
        self.armed: tuple | None = None  # (menu, line) of the last tap
        self.can_switch = True

    @property
    def menu(self) -> Menu:
        """Return the menu shown."""
        return self.stack[-1][0]

    def draw(self, canvas: Canvas) -> None:
        """Draw the header, the menu box and the status line."""
        rows, cols = canvas.size
        canvas.clear('bg')
        product = self.session.product
        canvas.put(0, 1, f'{product.title} configuration', 'title', bold=True)
        files = f'site {product.site_file or "-"}   env {product.env_file or "-"}'
        path = ' > '.join(level[0].title for level in self.stack[1:]) or files
        canvas.put(1, 1, clip(path, cols - 2), 'bg')
        labels = [b for b in BUTTONS if b[1] != 'switch' or self.can_switch]
        self.hits, used = mouse.bar(canvas, rows - 1, labels)
        y, x, height, width = 2, 2, rows - 4 - used, cols - 4
        canvas.box(y, x, height, width, 'box', self.menu.title)
        help_lines = textwrap.wrap(HELP, max(width - 4, 20))[:3]
        for i, line in enumerate(help_lines):
            canvas.put(y + 1 + i, x + 2, line, 'tag')
        top = y + 2 + len(help_lines)
        self._items(canvas, top, x + 2, y + height - 1 - top, width - 4)
        pending = len(self.session.store.changes()) + len(
            self.session.env.changes() if self.session.env else []
        )
        status = self.status
        if pending:
            status = f'{pending} unsaved change(s), <s> saves   {status}'
        canvas.put(rows - 1 - used, 1, clip(status, cols - 2), 'bg')

    def _items(self, canvas: Canvas, y: int, x: int, height: int, width: int) -> None:
        level = self.stack[-1]
        items = self.menu.items
        if not items:
            canvas.put(y, x, '(empty)', 'tag')
            return
        level[1] = min(level[1], len(items) - 1)
        level[2] = min(max(level[2], level[1] - height + 1), level[1])
        self.rows = {}
        for row, index in enumerate(range(level[2], min(level[2] + height, len(items)))):
            self.rows[y + row] = index
            text, tag, changed = self.line(items[index])
            selected = index == level[1]
            style = 'select' if selected else 'changed' if changed else 'box'
            line = clip(text, width - len(tag) - 2).ljust(width - len(tag) - 1)
            canvas.put(y + row, x, line, style)
            canvas.put(y + row, x + width - len(tag), tag, 'select' if selected else 'tag')

    def line(self, item: Item) -> tuple[str, str, bool]:
        """Return (text, source tag, changed) of a menu line."""
        if item.menu is not None:
            return f'    {item.label}  --->', '', False
        if item.option is not None:
            store = self.session.store
            value, source = store.value(item.option), store.source(item.option)
            return (
                _entry(item.option.kind == 'bool', value, item.label),
                source,
                source == 'changed',
            )
        env = self.session.env
        value, source = env.value(item.env), env.source(item.env)
        is_bool = item.env.is_bool or value in ('true', 'false')
        return (
            _entry(is_bool, value == 'true' if is_bool else value, item.label),
            source,
            (source == 'changed'),
        )

    def handle(self, key: int, canvas: Canvas) -> str | None:
        """Handle a key; return 'quit' or 'save' for the app."""
        level, items = self.stack[-1], self.menu.items
        self.status = ''
        moves = {
            curses.KEY_UP: -1,
            curses.KEY_DOWN: 1,
            curses.KEY_PPAGE: -10,
            curses.KEY_NPAGE: 10,
        }
        if key in moves and items:
            level[1] = min(max(level[1] + moves[key], 0), len(items) - 1)
        elif key == curses.KEY_HOME:
            level[1] = 0
        elif key == curses.KEY_END:
            level[1] = max(len(items) - 1, 0)
        elif key in (KEY_ESC, curses.KEY_LEFT, ord('q'), *KEY_BACK):
            if len(self.stack) == 1:
                return 'quit'
            self.stack.pop()
        elif key == ord('s'):
            return 'save'
        elif key == ord('/'):
            self._search(canvas)
        elif items:
            self._on_item(key, items[level[1]], canvas)
        return None

    def click(self, tap: mouse.Tap, canvas: Canvas) -> str | None:
        """Handle a tap or the wheel: select a line, open or edit it on a second tap."""
        level, items = self.stack[-1], self.menu.items
        if tap.wheel:
            return self.handle(curses.KEY_DOWN if tap.wheel > 0 else curses.KEY_UP, canvas)
        action = mouse.hit(self.hits, tap.y, tap.x)
        if action is not None:
            return self.act(action, canvas)
        index = self.rows.get(tap.y)
        if index is None or not items:
            return None
        level[1] = index
        if self.armed == (id(self.menu), index):  # the second tap on the line opens or edits it
            self.armed = None
            self._on_item(KEY_ENTER[0], items[index], canvas)
        else:
            self.armed = (id(self.menu), index)
        return None

    def act(self, action: str, canvas: Canvas) -> str | None:
        """Do a button: save, find, help, default, back, switch or quit."""
        keys = {'save': ord('s'), 'find': ord('/'), 'help': ord('?'), 'default': ord('d')}
        if action in keys:
            return self.handle(keys[action], canvas)
        if action == 'back':
            return self.handle(KEY_ESC, canvas)
        return action if action in ('switch', 'quit') else None

    def _on_item(self, key: int, item: Item, canvas: Canvas) -> None:
        if key in (*KEY_ENTER, curses.KEY_RIGHT) and item.menu is not None:
            self.stack.append([item.menu, 0, 0])
        elif key in (*KEY_ENTER, ord(' ')):
            self._edit(item, canvas, toggle_only=key == ord(' '))
        elif key == ord('?'):
            dialogs.message(canvas, item.label, help_text.lines(self.session, item))
        elif key == ord('d'):
            self._reset(item)

    def _search(self, canvas: Canvas) -> None:
        text = dialogs.text_input(canvas, 'Search', ['Part of a name or description:'], '')
        if text:
            found = search(self.session.menu, text)
            if not found.items:
                self.status = f'nothing matches "{text}"'
                return
            self.stack.append([found, 0, 0])

    def _reset(self, item: Item) -> None:
        if item.option is not None:
            self.session.store.reset(item.option)
        elif item.env is not None:
            self.session.env.reset(item.env)

    def _edit(self, item: Item, canvas: Canvas, toggle_only: bool) -> None:
        if item.option is not None:
            self._edit_option(item, canvas, toggle_only)
        elif item.env is not None:
            self._edit_env(item, canvas, toggle_only)

    def _edit_option(self, item: Item, canvas: Canvas, toggle_only: bool) -> None:
        store, option = self.session.store, item.option
        value = store.value(option)
        if option.kind == 'bool':
            self.status = store.set(option, not value) or ''
            return
        if toggle_only:
            return
        if option.choices:
            names = [format_choice(c) for c in option.choices]
            shown = format_choice(value)
            current = names.index(shown) if shown in names else 0
            picked = dialogs.choose(canvas, option.name, names, current)
            if picked is not None:
                self.status = store.set(option, option.choices[picked]) or ''
            return
        text = format_value(value)
        while True:
            info = help_text.lines(self.session, item, short=True)
            text = dialogs.text_input(canvas, option.name, info, text)
            if text is None:
                return
            parsed, problem = parse_value(option, text)
            problem = problem or store.set(option, parsed)
            if not problem:
                return
            dialogs.message(canvas, 'Not accepted', [problem])

    def _edit_env(self, item: Item, canvas: Canvas, toggle_only: bool) -> None:
        env, key = self.session.env, item.env
        value = env.value(key)
        if key.is_bool or value in ('true', 'false'):
            env.set(key, 'false' if value == 'true' else 'true')
        elif not toggle_only:
            text = dialogs.text_input(canvas, key.name, [key.doc or key.name], value)
            if text is not None:
                env.set(key, text.strip())


def _entry(is_bool: bool, value, label: str) -> str:
    if is_bool:
        return f'[{"*" if value else " "}] {label}'
    return f'({clip(format_value(value), VALUE_WIDTH)}) {label}'
