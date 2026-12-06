"""Secrets: the key and the password come from files of mode 0600, never from parameters."""

from __future__ import annotations

import os

import pytest

from dharma_bridge.core.secrets import SecretError, read_key, read_password

KEY = '5c1e0b1f6d0a4c27a3f1e98d2b74c6509e8f7a6b5c4d3e2f1a0b9c8d7e6f5a4b'


def secret(tmp_path, name: str, text: str, mode: int = 0o600) -> str:
    path = tmp_path / name
    path.write_text(text)
    os.chmod(path, mode)
    return str(path)


def test_key_and_password(tmp_path):
    assert read_key(secret(tmp_path, 'key', KEY + '\n')) == bytes.fromhex(KEY)
    assert read_password(secret(tmp_path, 'pw', 'secret\n')) == 'secret'


def test_password_keeps_inner_spaces(tmp_path):
    assert read_password(secret(tmp_path, 'pw', ' a b \r\n')) == ' a b '


def test_home_is_expanded(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    secret(tmp_path, 'pw', 'secret')
    assert read_password('~/pw') == 'secret'


@pytest.mark.parametrize('mode', [0o644, 0o640, 0o604, 0o660])
def test_readable_by_others_is_refused(tmp_path, mode):
    with pytest.raises(SecretError, match='0600'):
        read_password(secret(tmp_path, 'pw', 'secret', mode))


def test_missing_name_file_or_text(tmp_path):
    with pytest.raises(SecretError, match='required'):
        read_password('')
    with pytest.raises(SecretError, match='cannot read'):
        read_password(str(tmp_path / 'none'))
    with pytest.raises(SecretError, match='empty'):
        read_password(secret(tmp_path, 'pw', '\n'))


def test_bad_key_never_shows_the_text(tmp_path):
    with pytest.raises(SecretError) as error:
        read_key(secret(tmp_path, 'key', KEY[:-2]))
    assert KEY[:16] not in str(error.value)
