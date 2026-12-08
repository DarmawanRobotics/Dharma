"""Primitives: X25519 (RFC 7748), ChaCha20-Poly1305 (RFC 8439), HKDF and the nonce."""

from __future__ import annotations

import hashlib
import hmac

import pytest

from dharma_bridge.core.crypto import (
    Aead,
    hkdf,
    nonce,
    open_sealed,
    random_private,
    seal,
    x25519,
    x25519_public,
)

ALICE = bytes.fromhex('77076d0a7318a57d3c16c17251b26645df4c2f87ebc0992ab177fba51db92c2a')
BOB = bytes.fromhex('5dab087e624a8a4b79e17f8b83800ee66f3bb1292618b6fd1c2f8b27ff88e0eb')


def test_x25519_rfc7748_section_6_1():
    alice_public = x25519_public(ALICE)
    bob_public = x25519_public(BOB)
    assert alice_public.hex() == '8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a'
    assert bob_public.hex() == 'de9edb7d7b7dc1b4d35b61c2ece435373f8343c85b78674dadfc7e146f882b4f'
    shared = '4a5d9d5ba4ce2de1728e3bf480350f25e07e21c947d19e3376f09b3c1e161742'
    assert x25519(ALICE, bob_public).hex() == shared
    assert x25519(BOB, alice_public).hex() == shared


@pytest.mark.parametrize('point', [bytes(32), (1).to_bytes(32, 'little')])
def test_x25519_low_order_point_gives_no_secret(point):
    assert x25519(ALICE, point) is None


def test_random_private_is_fresh():
    assert len(random_private()) == 32
    assert random_private() != random_private()


KEY = bytes(range(0x80, 0xA0))
NONCE = bytes.fromhex('070000004041424344454647')
AAD = bytes.fromhex('50515253c0c1c2c3c4c5c6c7')
TEXT = (
    b"Ladies and Gentlemen of the class of '99: If I could offer you only one tip for "
    b'the future, sunscreen would be it.'
)
SEALED = (
    'd31a8d34648e60db7b86afbc53ef7ec2a4aded51296e08fea9e2b5a736ee62d6'
    '3dbea45e8ca9671282fafb69da92728b1a71de0a9e060b2905d6a5b67ecd3b36'
    '92ddbd7f2d778b8c9803aee328091b58fab324e4fad675945585808b4831d7bc'
    '3ff4def08e4b7a9de576d26586cec64b6116'
    '1ae10b594f09e26a7e902ecbd0600691'
)


def test_aead_rfc8439_section_2_8_2():
    sealed = seal(KEY, NONCE, AAD, TEXT)
    assert sealed.hex() == SEALED
    assert open_sealed(KEY, NONCE, AAD, sealed) == TEXT


def test_aead_refuses_changes():
    sealed = bytes.fromhex(SEALED)
    assert open_sealed(KEY, NONCE, AAD + b'x', sealed) is None
    assert open_sealed(KEY, NONCE, AAD, sealed[:-1] + bytes([sealed[-1] ^ 1])) is None
    assert open_sealed(KEY, NONCE, AAD, bytes([sealed[0] ^ 1]) + sealed[1:]) is None
    assert open_sealed(bytes(32), NONCE, AAD, sealed) is None
    assert open_sealed(KEY, NONCE, AAD, sealed[:15]) is None


def test_empty_plaintext_is_the_tag_alone():
    sealed = seal(KEY, NONCE, b'', b'')
    assert len(sealed) == 16
    assert open_sealed(KEY, NONCE, b'', sealed) == b''


def test_one_aead_used_again_and_again_gives_the_same_bytes():
    """A channel keeps one Aead per direction: each use matches a fresh cipher's bytes."""
    aead = Aead(KEY)
    for counter in range(3):
        assert aead.seal(nonce(counter), AAD, TEXT) == seal(KEY, nonce(counter), AAD, TEXT)
    sealed = bytes.fromhex(SEALED)
    assert aead.seal(NONCE, AAD, TEXT) == sealed
    assert aead.open(NONCE, AAD + b'x', sealed) is None  # a refusal leaves it as it was
    assert aead.open(NONCE, AAD, sealed[:15]) is None
    assert aead.open(NONCE, AAD, sealed) == TEXT


def test_nonce_is_four_zero_bytes_then_the_counter():
    assert nonce(0) == bytes(12)
    assert nonce(0x0102).hex() == '000000000201000000000000'


def test_hkdf_is_the_noise_one():
    ck, ikm = bytes(range(32)), b'material'
    temp = hmac.new(ck, ikm, hashlib.sha256).digest()
    first = hmac.new(temp, b'\x01', hashlib.sha256).digest()
    second = hmac.new(temp, first + b'\x02', hashlib.sha256).digest()
    third = hmac.new(temp, second + b'\x03', hashlib.sha256).digest()
    assert hkdf(ck, ikm, 2) == [first, second]
    assert hkdf(ck, ikm, 3) == [first, second, third]
