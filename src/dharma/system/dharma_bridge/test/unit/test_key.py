"""Key text: 64 hex digits, spaces and colons allowed."""

from __future__ import annotations

import pytest

from dharma_bridge.core.key import parse_key

KEY = bytes.fromhex('5c1e0b1f6d0a4c27a3f1e98d2b74c6509e8f7a6b5c4d3e2f1a0b9c8d7e6f5a4b')


def test_forms_people_write():
    text = KEY.hex()
    assert parse_key(text) == parse_key(text.upper()) == KEY
    assert parse_key(' '.join(text[i : i + 4] for i in range(0, 64, 4)) + '\n') == KEY
    assert parse_key(':'.join(text[i : i + 2] for i in range(0, 64, 2))) == KEY


@pytest.mark.parametrize(
    'bad',
    ['', 'x', KEY.hex()[1:], KEY.hex() + '0', 'g' + KEY.hex()[1:], '0x' + KEY.hex()],
)
def test_not_a_key(bad):
    with pytest.raises(ValueError, match='64 hex digits'):
        parse_key(bad)


def test_error_never_shows_the_text():
    with pytest.raises(ValueError) as error:
        parse_key(KEY.hex()[:-1] + 'z')
    assert KEY.hex()[:10] not in str(error.value)
