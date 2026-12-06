"""Noise NNpsk0: the robot answers the app's handshake with the vectors' bytes and keys."""

from __future__ import annotations

import pytest

from dharma_bridge.core.apci import Apci
from dharma_bridge.core.noise import (
    HANDSHAKE_SIZE,
    NAME,
    PROLOGUE,
    Initiator,
    SymmetricState,
    respond,
)
from dharma_bridge.core.types import APCI_SIZE, Format, UFunction


def parts(vectors, name: str) -> tuple:
    data = bytes.fromhex(vectors[name])
    return data[:APCI_SIZE], data[APCI_SIZE:]


def test_constants_are_the_apps():
    assert NAME == b'Noise_NNpsk0_25519_ChaChaPoly_SHA256'
    assert PROLOGUE == b'pashupati-teleop-v2'
    assert HANDSHAKE_SIZE == 48


def test_robot_answer_and_keys(vectors):
    """Check 2: the robot ephemeral on startdt_act gives startdt_con and both keys."""
    head, message = parts(vectors, 'startdt_act')
    robot = bytes.fromhex(vectors['robot_ephemeral'])
    answer, keys = respond(bytes.fromhex(vectors['key']), head, message, robot)
    assert answer == parts(vectors, 'startdt_con')[1]
    assert keys.receive.hex() == vectors['key_to_robot']
    assert keys.send.hex() == vectors['key_to_handheld']


def test_initiator_makes_the_request_and_reads_the_answer(vectors):
    head, message = parts(vectors, 'startdt_act')
    key, handheld = bytes.fromhex(vectors['key']), bytes.fromhex(vectors['handheld_ephemeral'])
    assert head == Apci(Format.U, UFunction.STARTDT_ACT, vectors['session'], 0).encode()
    initiator = Initiator(key, head, handheld)
    assert initiator.message == message
    keys = initiator.finish(parts(vectors, 'startdt_con')[1])
    assert keys.send.hex() == vectors['key_to_robot']
    assert keys.receive.hex() == vectors['key_to_handheld']


def test_fresh_ephemerals_agree(vectors):
    key = bytes.fromhex(vectors['key'])
    head = Apci(Format.U, UFunction.STARTDT_ACT, 99, 0).encode()
    initiator = Initiator(key, head)
    answer, robot_keys = respond(key, head, initiator.message)
    keys = initiator.finish(answer)
    assert (keys.send, keys.receive) == (robot_keys.receive, robot_keys.send)
    assert keys.send != keys.receive


def test_another_key_or_session_is_refused(vectors):
    head, message = parts(vectors, 'startdt_act')
    key = bytearray.fromhex(vectors['key'])
    key[0] ^= 1
    assert respond(bytes(key), head, message) is None
    other = Apci(Format.U, UFunction.STARTDT_ACT, vectors['session'] + 1, 0).encode()
    assert respond(bytes.fromhex(vectors['key']), other, message) is None


@pytest.mark.parametrize('index', range(HANDSHAKE_SIZE))
def test_changed_byte_is_refused(vectors, index):
    head, message = parts(vectors, 'startdt_act')
    changed = bytearray(message)
    changed[index] ^= 1
    assert respond(bytes.fromhex(vectors['key']), head, bytes(changed)) is None


def test_wrong_length_is_refused(vectors):
    head, message = parts(vectors, 'startdt_act')
    key = bytes.fromhex(vectors['key'])
    assert respond(key, head, message[:-1]) is None
    assert respond(key, head, message + b'\x00') is None


def test_changed_answer_is_refused_by_the_initiator(vectors):
    head, _ = parts(vectors, 'startdt_act')
    key, handheld = bytes.fromhex(vectors['key']), bytes.fromhex(vectors['handheld_ephemeral'])
    answer = bytearray(parts(vectors, 'startdt_con')[1])
    answer[-1] ^= 1
    assert Initiator(key, head, handheld).finish(bytes(answer)) is None


def test_low_order_ephemeral_ends_the_handshake(vectors):
    """Someone with the key sends a low-order point: the all-zero secret ends it."""
    key = bytes.fromhex(vectors['key'])
    head = Apci(Format.U, UFunction.STARTDT_ACT, 5, 0).encode()
    state = SymmetricState(key, PROLOGUE + head)
    public = bytes(32)
    state.mix_ephemeral(public)
    message = public + state.encrypt_and_hash(b'')
    assert respond(key, head, message) is None
