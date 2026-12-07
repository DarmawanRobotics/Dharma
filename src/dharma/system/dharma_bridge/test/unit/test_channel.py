"""Sealed APDUs of one session: the vectors open and seal byte for byte."""

from __future__ import annotations

import pytest

from dharma_bridge.core.apci import Apci
from dharma_bridge.core.asdu import parse_asdu
from dharma_bridge.core.channel import Channel, CounterExhaustedError
from dharma_bridge.core.elements import decode_json, decode_time, decode_triple
from dharma_bridge.core.noise import SessionKeys
from dharma_bridge.core.types import MAX_COUNTER, Format, UFunction

ADDRESS = ('192.0.2.7', 40000)


def robot(vectors) -> Channel:
    keys = SessionKeys(
        receive=bytes.fromhex(vectors['key_to_robot']),
        send=bytes.fromhex(vectors['key_to_handheld']),
    )
    return Channel(vectors['session'], ADDRESS, keys)


def handheld(vectors) -> Channel:
    keys = SessionKeys(
        receive=bytes.fromhex(vectors['key_to_handheld']),
        send=bytes.fromhex(vectors['key_to_robot']),
    )
    return Channel(vectors['session'], ADDRESS, keys)


def test_handheld_datagrams_open(vectors):
    """Check 4: each from_handheld datagram opens to its asdu, once."""
    channel = robot(vectors)
    for entry in vectors['from_handheld']:
        datagram = bytes.fromhex(entry['datagram'])
        apci, body = channel.open(datagram)
        assert (apci.format, apci.counter) == (Format.I, entry['counter'])
        assert body.hex() == entry['asdu']
        element = parse_asdu(body).element
        if 'values' in entry:
            assert list(decode_triple(element)) == entry['values']
        if 'time' in entry:
            assert decode_time(element) == entry['time']
        if 'json' in entry:
            assert decode_json(element) == entry['json']
        assert channel.open(datagram) is None, 'a second open must fail'


def test_stopdt_act_opens_empty(vectors):
    """Check 5: the STOPDT act opens to an empty body at counter 5."""
    apci, body = robot(vectors).open(bytes.fromhex(vectors['stopdt_act']['datagram']))
    assert (apci.format, apci.control, apci.counter, body) == (
        Format.U,
        UFunction.STOPDT_ACT,
        5,
        b'',
    )


def test_robot_seals_the_vectors(vectors):
    """Check 6: sealing each from_robot asdu in order gives each datagram byte for byte."""
    channel = robot(vectors)
    for entry in vectors['from_robot']:
        assert channel.seal(bytes.fromhex(entry['asdu'])).hex() == entry['datagram'], entry['name']
    assert channel.counter == len(vectors['from_robot'])


def test_seal_stop_round_trip(vectors):
    sender, receiver = robot(vectors), handheld(vectors)
    stop = sender.seal_stop()
    assert len(stop) == 32
    apci, body = receiver.open(stop)
    assert (apci.control, body) == (UFunction.STOPDT_ACT, b'')


def test_changed_or_foreign_datagrams_are_dropped(vectors):
    channel = robot(vectors)
    datagram = bytearray.fromhex(vectors['from_handheld'][1]['datagram'])
    changed = bytes(datagram[:-1]) + bytes([datagram[-1] ^ 1])
    assert channel.open(changed) is None
    other_session = Apci(Format.I, 0, vectors['session'] + 1, 1).encode() + bytes(datagram[16:])
    assert channel.open(other_session) is None
    assert channel.open(bytes(datagram[:20])) is None
    assert channel.open(b'') is None
    assert channel.open(bytes(datagram)) is not None  # the failures marked nothing


def test_robot_datagram_does_not_open_at_the_robot(vectors):
    """The two directions use different keys: a reflected datagram is dropped."""
    channel = robot(vectors)
    assert channel.open(bytes.fromhex(vectors['from_robot'][0]['datagram'])) is None


def test_counter_limit(vectors):
    channel = robot(vectors)
    channel.counter = MAX_COUNTER - 1
    channel.seal(b'x')
    with pytest.raises(CounterExhaustedError):
        channel.seal(b'x')
    with pytest.raises(CounterExhaustedError):
        channel.seal_stop()
