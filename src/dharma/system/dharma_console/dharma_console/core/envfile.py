"""The product's env file (KEY=value lines read by bash and systemd), documented by its example."""

from __future__ import annotations

from dataclasses import dataclass
import re
import shlex

LINE_RE = re.compile(r'^\s*(?:export\s+)?([A-Za-z_][A-Za-z0-9_]*)=(.*)$')
BOOLS = ('true', 'false')


@dataclass(frozen=True)
class EnvKey:
    """One documented key: its example value and the comment above it."""

    name: str
    default: str
    doc: str

    @property
    def is_bool(self) -> bool:
        """Return True for a true/false switch."""
        return self.default in BOOLS


def unquote(text: str) -> str:
    """Return a value without its quotes, as bash reads it."""
    text = text.strip()
    try:
        parts = shlex.split(text, comments=False, posix=True)
    except ValueError:
        return text
    return ' '.join(parts) if parts else ''


def quote(value: str) -> str:
    """Return a value as written to the file: double quotes when it has spaces or specials."""
    if value and re.fullmatch(r'[A-Za-z0-9_./:@,+=%-]*', value):
        return value
    return '"' + value.replace('\\', '\\\\').replace('"', '\\"').replace('$', '\\$') + '"'


def parse_example(text: str) -> list[EnvKey]:
    """Return the keys of an example file; keys below one comment block share it as their doc."""
    keys, doc, header, after_key = [], [], True, False
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith('#'):
            doc = [] if after_key else doc
            doc.append(stripped.lstrip('#').strip())
            after_key = False
            continue
        match = LINE_RE.match(line)
        if match:
            text_doc = '' if header else ' '.join(d for d in doc if d)
            keys.append(EnvKey(match.group(1), unquote(match.group(2)), text_doc))
            header, after_key = False, True
            continue
        doc, header, after_key = [], False, False
    return keys


class EnvFile:
    """An env file edited line by line, keeping comments and order."""

    def __init__(self, text: str = ''):
        self.lines = text.splitlines()

    def names(self) -> list[str]:
        """Return the keys the file sets, in order."""
        return [m.group(1) for m in map(LINE_RE.match, self.lines) if m]

    def get(self, name: str) -> str | None:
        """Return the value of a key, or None when the file does not set it."""
        for line in self.lines:
            match = LINE_RE.match(line)
            if match and match.group(1) == name:
                return unquote(match.group(2))
        return None

    def set(self, name: str, value: str) -> None:
        """Set a key in place, or append it."""
        for i, line in enumerate(self.lines):
            match = LINE_RE.match(line)
            if match and match.group(1) == name:
                self.lines[i] = f'{name}={quote(value)}'
                return
        self.lines.append(f'{name}={quote(value)}')

    def text(self) -> str:
        """Return the file content."""
        return '\n'.join(self.lines) + '\n' if self.lines else ''
