"""The key and the password: read from files of mode 0600, never shown in an error."""

from __future__ import annotations

import os
import stat

from dharma_bridge.core.key import parse_key
from dharma_utils.io import expand


class SecretError(ValueError):
    """A secret file is missing, readable by others, empty or malformed."""


def read_secret(path: str, what: str) -> str:
    """Return the text of a secret file without its line end; raise SecretError."""
    if not path:
        raise SecretError(f'the {what} file is required')
    full = expand(path)
    try:
        mode = os.stat(full).st_mode
        with open(full, encoding='utf-8') as f:
            text = f.read()
    except (OSError, UnicodeDecodeError) as error:
        raise SecretError(f'cannot read the {what} file {full}: {type(error).__name__}') from None
    if stat.S_IMODE(mode) & 0o077:
        raise SecretError(f'the {what} file {full} must have mode 0600 (chmod 600 {full})')
    text = text.rstrip('\r\n')
    if not text.strip():
        raise SecretError(f'the {what} file {full} is empty')
    return text


def read_key(path: str) -> bytes:
    """Return the 32-byte key of a key file."""
    try:
        return parse_key(read_secret(path, 'key'))
    except SecretError:
        raise
    except ValueError as error:
        raise SecretError(f'the key file {expand(path)}: {error}') from None


def read_password(path: str) -> str:
    """Return the session password of a password file."""
    return read_secret(path, 'password')
