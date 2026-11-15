"""Writing the edited files: directly when writable, else through sudo (with a .bak copy)."""

from __future__ import annotations

import os
import stat
import tempfile

from dharma_utils.io import backup_file, write_text_atomic


def writable(path: str) -> bool:
    """Return True when this user can replace the file (or create it)."""
    if os.path.exists(path):
        return os.access(path, os.W_OK) and os.access(os.path.dirname(path) or '.', os.W_OK)
    parent = os.path.dirname(os.path.abspath(path))
    return os.path.isdir(parent) and os.access(parent, os.W_OK)


def write_direct(path: str, text: str) -> None:
    """Back the file up as .bak and replace it atomically."""
    backup_file(path)
    write_text_atomic(path, text)


def staged(text: str) -> str:
    """Write text to a temporary file for sudo to install; return its path."""
    fd, path = tempfile.mkstemp(prefix='dharma-console-', suffix='.tmp')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


def sudo_commands(path: str, source: str) -> list[list[str]]:
    """Return the commands that back the file up and install source in its place."""
    mode, owner, group = '644', 'root', 'root'
    if os.path.exists(path):
        info = os.stat(path)
        mode = oct(stat.S_IMODE(info.st_mode))[2:]
        owner, group = str(info.st_uid), str(info.st_gid)
    commands = []
    if os.path.exists(path):
        commands.append(['sudo', 'cp', '-p', path, f'{path}.bak'])
    else:
        commands.append(['sudo', 'mkdir', '-p', os.path.dirname(os.path.abspath(path))])
    commands.append(['sudo', 'install', '-m', mode, '-o', owner, '-g', group, source, path])
    return commands
