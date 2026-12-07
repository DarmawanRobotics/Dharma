"""ASDU: type, cause, station and the information objects, parsed strictly."""

from __future__ import annotations

from dharma_bridge.core.asdu import Asdu, parse_asdu
from dharma_bridge.core.types import ANY_STATION, NEGATIVE, Cause, TypeId


def test_encode_layout():
    asdu = Asdu(TypeId.C_TS_NA_1, Cause.ACTIVATION_CON, ((0, b'\x01\x02'),), station=1)
    assert asdu.encode().hex() == '6807010001000002000102'


def test_round_trip_with_several_objects():
    asdu = Asdu(TypeId.C_NC_NA_1, Cause.ACTIVATION, ((0, b'{}'), (3, b'')), ANY_STATION)
    assert parse_asdu(asdu.encode()) == asdu


def test_cause_code_and_negative_bit():
    asdu = Asdu(TypeId.C_NC_NA_1, Cause.ACTIVATION_TERM | NEGATIVE, ((0, b'{}'),))
    assert asdu.negative and asdu.code == Cause.ACTIVATION_TERM
    plain = Asdu(TypeId.C_NC_NA_1, Cause.ACTIVATION_TERM, ((0, b'{}'),))
    assert not plain.negative and plain.code == Cause.ACTIVATION_TERM


def test_element_is_the_first_object():
    assert Asdu(1, 1, ((0, b'a'), (1, b'b'))).element == b'a'


def test_unknown_type_still_parses():
    data = Asdu(77, Cause.ACTIVATION, ((0, b'x'),)).encode()
    assert parse_asdu(data).type == 77


def test_strict_length():
    data = Asdu(TypeId.C_TS_NA_1, Cause.ACTIVATION, ((0, bytes(8)),), ANY_STATION).encode()
    assert parse_asdu(data[:-1]) is None  # too few
    assert parse_asdu(data + b'\x00') is None  # left over
    assert parse_asdu(data[:4]) is None  # shorter than the head
    assert parse_asdu(data[:5]) is None  # an object announced, none there


def test_count_zero_is_not_an_asdu():
    assert parse_asdu(bytes([1, 1, 1, 0, 0])) is None


def test_vector_asdus_round_trip(vectors):
    """Check 1: every asdu of the vectors parses and encodes back to the same bytes."""
    entries = vectors['from_handheld'] + vectors['from_robot']
    for entry in entries:
        data = bytes.fromhex(entry['asdu'])
        asdu = parse_asdu(data)
        assert asdu is not None, entry['name']
        assert asdu.encode() == data, entry['name']
    handheld = {parse_asdu(bytes.fromhex(e['asdu'])).station for e in vectors['from_handheld']}
    robot = {parse_asdu(bytes.fromhex(e['asdu'])).station for e in vectors['from_robot']}
    assert handheld == {ANY_STATION}
    assert robot == {1}
