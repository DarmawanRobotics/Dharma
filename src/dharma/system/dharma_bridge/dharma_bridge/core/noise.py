"""Noise_NNpsk0_25519_ChaChaPoly_SHA256: the robot's responder, and an initiator for tests."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_bridge.core.crypto import (
    hkdf,
    nonce,
    open_sealed,
    random_private,
    seal,
    sha256,
    x25519,
    x25519_public,
)
from dharma_bridge.core.types import KEY_SIZE, TAG_SIZE

NAME = b'Noise_NNpsk0_25519_ChaChaPoly_SHA256'
PROLOGUE = b'pashupati-teleop-v2'  # a protocol constant: changing it means protocol version 3
HANDSHAKE_SIZE = KEY_SIZE + TAG_SIZE  # an ephemeral public key and the tag of an empty payload


@dataclass(frozen=True)
class SessionKeys:
    """Transport keys of one end: what it opens with and what it seals with."""

    receive: bytes
    send: bytes


class SymmetricState:
    """Noise's symmetric state of one handshake; prologue is what both ends agree on."""

    def __init__(self, psk: bytes, prologue: bytes):
        self.h = sha256(NAME)  # the name is 36 bytes, longer than the hash: hashed
        self.ck = self.h
        self.k = b''
        self.n = 0
        self.mix_hash(prologue)
        self.ck, temp, self.k = hkdf(self.ck, psk, 3)  # psk0: the key before anything else
        self.mix_hash(temp)

    def mix_hash(self, data: bytes):
        """Hash data into h."""
        self.h = sha256(self.h + data)

    def mix_key(self, material: bytes):
        """Derive a new chaining key and cipher key from material."""
        self.ck, self.k = hkdf(self.ck, material, 2)
        self.n = 0

    def mix_ephemeral(self, public: bytes):
        """Process an e token; with a pre-shared key it goes into the chaining key too."""
        self.mix_hash(public)
        self.mix_key(public)

    def encrypt_and_hash(self, plaintext: bytes) -> bytes:
        """Seal plaintext with h as associated data and hash the result."""
        sealed = seal(self.k, nonce(self.n), self.h, plaintext)
        self.n += 1
        self.mix_hash(sealed)
        return sealed

    def decrypt_and_hash(self, sealed: bytes) -> bytes | None:
        """Open sealed with h as associated data and hash it; None when the tag fails."""
        plaintext = open_sealed(self.k, nonce(self.n), self.h, sealed)
        if plaintext is None:
            return None
        self.n += 1
        self.mix_hash(sealed)
        return plaintext

    def split(self) -> tuple:
        """Return the transport keys: the initiator's sending key, then the responder's."""
        first, second = hkdf(self.ck, b'', 2)
        return first, second


def respond(psk: bytes, act_apci: bytes, message: bytes, ephemeral: bytes | None = None):
    """Return (message 2, robot keys) for message 1, or None when it was not made with psk."""
    if len(message) != HANDSHAKE_SIZE:
        return None
    state = SymmetricState(psk, PROLOGUE + act_apci)
    theirs = message[:KEY_SIZE]
    state.mix_ephemeral(theirs)
    if state.decrypt_and_hash(message[KEY_SIZE:]) is None:
        return None
    private = ephemeral if ephemeral is not None else random_private()
    public = x25519_public(private)
    state.mix_ephemeral(public)
    secret = x25519(private, theirs)
    if secret is None:
        return None
    state.mix_key(secret)
    answer = public + state.encrypt_and_hash(b'')
    from_handheld, to_handheld = state.split()
    return answer, SessionKeys(receive=from_handheld, send=to_handheld)


class Initiator:
    """The handheld's end of the handshake (tests and tools; the robot never starts one)."""

    def __init__(self, psk: bytes, act_apci: bytes, ephemeral: bytes | None = None):
        self._private = ephemeral if ephemeral is not None else random_private()
        self._state = SymmetricState(psk, PROLOGUE + act_apci)
        public = x25519_public(self._private)
        self._state.mix_ephemeral(public)
        self.message = public + self._state.encrypt_and_hash(b'')

    def finish(self, answer: bytes) -> SessionKeys | None:
        """Return the handheld's keys from message 2, or None when it does not authenticate."""
        if len(answer) != HANDSHAKE_SIZE:
            return None
        theirs = answer[:KEY_SIZE]
        self._state.mix_ephemeral(theirs)
        secret = x25519(self._private, theirs)
        if secret is None:
            return None
        self._state.mix_key(secret)
        if self._state.decrypt_and_hash(answer[KEY_SIZE:]) is None:
            return None
        to_robot, to_handheld = self._state.split()
        return SessionKeys(receive=to_handheld, send=to_robot)
