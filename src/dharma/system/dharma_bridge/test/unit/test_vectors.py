"""The app's test vectors: the copy is the one the app tests against."""

from __future__ import annotations

import hashlib
from pathlib import Path

VECTORS = Path(__file__).resolve().parents[1] / 'vectors' / 'protocol_v2.json'

SOURCE_COMMIT = '0d656dfb2c3ad0106324a96dcbfc1255ab7405c1'
SHA256 = '03a68809b9f82e4fb361a2d6404ad5674103ef234daed0cf6106ffd8abbb0935'


def test_copy_is_unchanged():
    """test/vectors/README.md: copied from the app at SOURCE_COMMIT, never edited."""
    assert hashlib.sha256(VECTORS.read_bytes()).hexdigest() == SHA256


def test_names_the_noise_protocol(vectors):
    assert vectors['noise'] == 'Noise_NNpsk0_25519_ChaChaPoly_SHA256'
