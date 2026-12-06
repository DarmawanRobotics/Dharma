"""APCI: the 16-byte header of every datagram."""

from __future__ import annotations

import struct

from dharma_bridge.core.apci import Apci, parse_apci
from dharma_bridge.core.types import APCI_SIZE, MAX_COUNTER, Format, UFunction


def test_layout_is_little_endian():
    head = Apci(Format.U, UFunction.STARTDT_ACT, 0x1A2B3C4D, 0).encode()
    assert head.hex() == '680203074d3c2b1a0000000000000000'
    assert len(head) == APCI_SIZE


def test_information_header_round_trip():
    apci = Apci(Format.I, 0, 7, 2**40 + 5)
    parsed = parse_apci(apci.encode() + b'body')
    assert parsed == apci
    assert parsed.version == 2


def test_other_version_parses_for_the_reject():
    head = struct.pack('<BBBBIQ', 0x68, 3, 3, 7, 1, 0)
    assert parse_apci(head).version == 3


def test_not_an_apdu():
    good = Apci(Format.I, 0, 1, 0).encode()
    assert parse_apci(good[:-1]) is None
    assert parse_apci(b'{' + good[1:]) is None
    assert parse_apci(b'') is None


def test_counter_at_or_above_two_to_the_63_is_not_an_apdu():
    top = struct.pack('<BBBBIQ', 0x68, 2, 0, 0, 1, MAX_COUNTER - 1)
    assert parse_apci(top).counter == MAX_COUNTER - 1
    assert parse_apci(struct.pack('<BBBBIQ', 0x68, 2, 0, 0, 1, MAX_COUNTER)) is None
    assert parse_apci(b'\x68\x02\x00\x00' + b'\x01' * 4 + b'\xff' * 8) is None


def test_vector_heads(vectors):
    act = parse_apci(bytes.fromhex(vectors['startdt_act']))
    assert (act.format, act.control, act.session) == (
        Format.U,
        UFunction.STARTDT_ACT,
        vectors['session'],
    )
    assert parse_apci(bytes.fromhex(vectors['startdt_con'])).control == UFunction.STARTDT_CON
    assert parse_apci(bytes.fromhex(vectors['startdt_rej'])).control == UFunction.STARTDT_REJ
    stop = parse_apci(bytes.fromhex(vectors['stopdt_act']['datagram']))
    assert (stop.control, stop.counter) == (UFunction.STOPDT_ACT, 5)
    for entry in vectors['from_handheld'] + vectors['from_robot']:
        head = parse_apci(bytes.fromhex(entry['datagram']))
        assert (head.format, head.counter) == (Format.I, entry['counter'])
