"""The console: menuconfig and monitor screens, saving with sudo and restarting the stack."""

from __future__ import annotations

import curses
import os
import subprocess

from dharma_console.core.files import staged, sudo_commands, writable, write_direct
from dharma_console.core.options import format_value
from dharma_console.core.session import ConfigSession
from dharma_console.tui import dialogs, mouse
from dharma_console.tui.canvas import KEY_TAB, Canvas


class App:
    """Switches between the screens it was given; saves and restarts on request."""

    def __init__(self, config=None, monitor=None, start: str = 'config'):
        self.screens = {'config': config, 'monitor': monitor}
        self.current = (
            start if self.screens.get(start) else next(k for k, v in self.screens.items() if v)
        )
        for screen in self.screens.values():
            if screen is not None:
                screen.can_switch = None not in self.screens.values()

    def run(self, stdscr) -> None:
        """Draw and handle keys and taps until the user quits."""
        curses.curs_set(0)
        stdscr.keypad(True)
        mouse.enable()
        canvas = Canvas(stdscr)
        while True:
            screen = self.screens[self.current]
            stdscr.timeout(screen.refresh_ms)
            canvas.backdrop = lambda screen=screen: screen.draw(canvas)
            screen.draw(canvas)
            stdscr.refresh()
            key = stdscr.getch()
            if key in (-1, curses.KEY_RESIZE):
                continue
            if key == KEY_TAB:
                self._switch()
                continue
            if key == curses.KEY_MOUSE:
                tap = mouse.read()
                action = screen.click(tap, canvas) if tap else None
            else:
                action = screen.handle(key, canvas)
            if action == 'switch':
                self._switch()
            elif action == 'save':
                self.save(stdscr, canvas)
            elif action == 'quit' and self._may_quit(stdscr, canvas):
                return

    def _switch(self) -> None:
        other = 'monitor' if self.current == 'config' else 'config'
        if self.screens.get(other) is not None:
            self.current = other

    def _session(self) -> ConfigSession | None:
        config = self.screens.get('config')
        return config.session if config is not None else None

    def _may_quit(self, stdscr, canvas: Canvas) -> bool:
        session = self._session()
        if session is None or not session.dirty():
            return True
        lines = ['There are unsaved changes.']
        choice = dialogs.ask(canvas, 'Quit', lines, ('Save', 'Discard', 'Cancel'))
        if choice == 0:
            return self.save(stdscr, canvas)
        return choice == 1

    def save(self, stdscr, canvas: Canvas) -> bool:
        """Show the changes, write the files and offer a restart; return True when saved."""
        session = self._session()
        if session is None or not session.dirty():
            dialogs.message(canvas, 'Save', ['Nothing to save.'])
            return True
        problems = session.store.problems()
        if problems:
            dialogs.message(canvas, 'Not saved: invalid values', problems)
            return False
        if dialogs.ask(canvas, 'Save these changes?', summary(session), ('Save', 'Cancel')) != 0:
            return False
        site_text = session.site_text()
        targets = [(session.product.site_file, site_text)] if session.store.changes() else []
        if session.env is not None and session.env.changes():
            targets.append((session.product.env_file, session.env.text()))
        error = self._write(stdscr, targets)
        if error:
            dialogs.message(canvas, 'Not saved', [error])
            return False
        session.committed(site_text)
        self._offer_restart(stdscr, canvas, session.product.restart)
        return True

    def _write(self, stdscr, targets: list[tuple[str, str]]) -> str:
        """Write every file; return an error message, '' when all were written."""
        for path, text in targets:
            if not path:
                return 'the product file names no file to write'
            if writable(path):
                try:
                    write_direct(path, text)
                except OSError as error:
                    return f'{path}: {error}'
                continue
            source = staged(text)
            try:
                code = suspended(stdscr, sudo_commands(path, source), 'saving')
            finally:
                os.unlink(source)
            if code != 0:
                return f'{path}: sudo failed (exit {code})'
        return ''

    def _offer_restart(self, stdscr, canvas: Canvas, command: str) -> None:
        if not command:
            dialogs.message(canvas, 'Saved', ['Restart the stack to apply the changes.'])
            return
        lines = ['Saved. The new values apply after a restart:', command]
        if dialogs.ask(canvas, 'Restart now?', lines, ('Restart', 'Later')) == 0:
            code = suspended(stdscr, [['sh', '-c', command]], 'restarting')
            result = 'restarted' if code == 0 else f'restart failed (exit {code})'
            dialogs.message(canvas, 'Restart', [result])


def summary(session: ConfigSession) -> list[str]:
    """Return one line per pending change."""
    out = []
    for c in session.store.changes():
        old = '-' if c.old is None else format_value(c.old)
        new = 'removed (back to inherited)' if c.remove else format_value(c.new)
        out.append(f'{c.option.node}: {c.option.name}  {old} -> {new}')
    if session.env is not None:
        for c in session.env.changes():
            out.append(f'{c.key.name}  {c.old if c.old is not None else "-"} -> {c.new}')
    return out


def suspended(stdscr, commands: list[list[str]], doing: str) -> int:
    """Leave curses, run the commands in the terminal (sudo may ask), come back; exit code."""
    curses.def_prog_mode()
    curses.endwin()
    print(f'\n{doing} ...', flush=True)
    code = 0
    try:
        for command in commands:
            code = subprocess.call(command)
            if code != 0:
                break
    except OSError as error:
        print(error)
        code = 127
    finally:
        curses.reset_prog_mode()
        stdscr.refresh()
    return code
