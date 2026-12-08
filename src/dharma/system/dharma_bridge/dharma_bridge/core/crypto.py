"""Primitives: X25519, ChaCha20-Poly1305 (pyca cryptography), SHA-256, HMAC and Noise's HKDF."""

from __future__ import annotations

import hashlib
import hmac
import os
import struct

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

from dharma_bridge.core.types import KEY_SIZE, TAG_SIZE

ZERO_SECRET = bytes(KEY_SIZE)


def random_private() -> bytes:
    """Return a fresh X25519 private key (32 random bytes; X25519 clamps them)."""
    return os.urandom(KEY_SIZE)


def x25519_public(private: bytes) -> bytes:
    """Return the public key of a private key."""
    public = X25519PrivateKey.from_private_bytes(private).public_key()
    return public.public_bytes(Encoding.Raw, PublicFormat.Raw)


def x25519(private: bytes, public: bytes) -> bytes | None:
    """Return the shared secret, or None for a point of low order (an all-zero secret)."""
    try:
        theirs = X25519PublicKey.from_public_bytes(public)
        secret = X25519PrivateKey.from_private_bytes(private).exchange(theirs)
    except ValueError:  # newer releases refuse a low-order point themselves
        return None
    return None if hmac.compare_digest(secret, ZERO_SECRET) else secret


class Aead:
    """ChaCha20-Poly1305 under one key, set up once for every seal and open (a channel's)."""

    def __init__(self, key: bytes):
        self._cipher = ChaCha20Poly1305(key)

    def seal(self, nonce_bytes: bytes, aad: bytes, plaintext: bytes) -> bytes:
        """Return the ciphertext followed by the 16-byte tag."""
        return self._cipher.encrypt(nonce_bytes, plaintext, aad)

    def open(self, nonce_bytes: bytes, aad: bytes, sealed: bytes) -> bytes | None:
        """Return the plaintext, or None when the tag does not match."""
        if len(sealed) < TAG_SIZE:
            return None
        try:
            return self._cipher.decrypt(nonce_bytes, bytes(sealed), aad)
        except InvalidTag:
            return None


def seal(key: bytes, nonce_bytes: bytes, aad: bytes, plaintext: bytes) -> bytes:
    """Return ChaCha20-Poly1305 ciphertext followed by the 16-byte tag."""
    return Aead(key).seal(nonce_bytes, aad, plaintext)


def open_sealed(key: bytes, nonce_bytes: bytes, aad: bytes, sealed: bytes) -> bytes | None:
    """Return the plaintext, or None when the tag does not match."""
    return Aead(key).open(nonce_bytes, aad, sealed)


def nonce(counter: int) -> bytes:
    """Return Noise's ChaChaPoly nonce: four zero bytes, then the counter as uint64."""
    return b'\x00\x00\x00\x00' + struct.pack('<Q', counter)


def sha256(data: bytes) -> bytes:
    """Return the SHA-256 digest."""
    return hashlib.sha256(data).digest()


def hmac_sha256(key: bytes, data: bytes) -> bytes:
    """Return HMAC-SHA256."""
    return hmac.new(key, data, hashlib.sha256).digest()


def hkdf(chaining_key: bytes, material: bytes, outputs: int) -> list:
    """Return Noise's HKDF outputs (2 or 3 blocks of 32 bytes)."""
    temp = hmac_sha256(chaining_key, material)
    out, last = [], b''
    for i in range(1, outputs + 1):
        last = hmac_sha256(temp, last + bytes([i]))
        out.append(last)
    return out
