"""The shared key as people write it: 64 hex digits, spaces and colons between them allowed."""

from __future__ import annotations

from dharma_bridge.core.types import KEY_SIZE

HEX = set('0123456789abcdefABCDEF')


def parse_key(text: str) -> bytes:
    """Return the 32-byte key; raise ValueError (without the text) for anything else."""
    digits = ''.join(text.split()).replace(':', '')
    if len(digits) != 2 * KEY_SIZE or not set(digits) <= HEX:
        raise ValueError(f'the key is {KEY_SIZE} bytes, written as 64 hex digits')
    return bytes.fromhex(digits)
