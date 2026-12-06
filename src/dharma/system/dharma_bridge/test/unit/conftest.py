"""Shared fixtures of the unit tests: the app's protocol v2 test vectors."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

VECTORS = Path(__file__).resolve().parents[1] / 'vectors' / 'protocol_v2.json'


@pytest.fixture(scope='session')
def vectors() -> dict:
    """The app's protocol v2 session (test/vectors/README.md)."""
    return json.loads(VECTORS.read_text(encoding='utf-8'))
