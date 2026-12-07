"""Env file values and their pending edits."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_console.core.envfile import EnvFile, EnvKey


@dataclass(frozen=True)
class EnvChange:
    """One pending edit of the env file."""

    key: EnvKey
    old: str | None
    new: str


class EnvStore:
    """The documented keys with the env file's values and the pending edits."""

    def __init__(self, keys: list[EnvKey], file: EnvFile):
        self.file = file
        documented = {k.name for k in keys}
        extra = [n for n in file.names() if n not in documented]
        self.keys = [*keys, *(EnvKey(n, '', 'not in the example file') for n in extra)]
        self.pending: dict[str, str] = {}

    def key(self, name: str) -> EnvKey | None:
        """Return the documented key with that name."""
        return next((k for k in self.keys if k.name == name), None)

    def value(self, key: EnvKey) -> str:
        """Return the value after saving: pending, the file's, or the example's."""
        if key.name in self.pending:
            return self.pending[key.name]
        current = self.file.get(key.name)
        return key.default if current is None else current

    def source(self, key: EnvKey) -> str:
        """Return 'changed', 'env' (set in the file) or 'example'."""
        if key.name in self.pending:
            return 'changed'
        return 'example' if self.file.get(key.name) is None else 'env'

    def set(self, key: EnvKey, value: str) -> None:
        """Schedule a new value (the file's own value clears the edit)."""
        current = self.file.get(key.name)
        if value == (key.default if current is None else current):
            self.pending.pop(key.name, None)
        else:
            self.pending[key.name] = value

    def reset(self, key: EnvKey) -> None:
        """Drop the pending edit of a key."""
        self.pending.pop(key.name, None)

    def changes(self) -> list[EnvChange]:
        """Return the pending edits in file order."""
        return [EnvChange(k, self.file.get(k.name), self.pending[k.name]) for k in self.keys
                if k.name in self.pending]  # fmt: skip

    def text(self) -> str:
        """Return the file content with the pending edits applied."""
        edited = EnvFile(self.file.text())
        for change in self.changes():
            edited.set(change.key.name, change.new)
        return edited.text()

    def commit(self) -> None:
        """Apply the pending edits to the file model (after it was written)."""
        self.file = EnvFile(self.text())
        self.pending.clear()
