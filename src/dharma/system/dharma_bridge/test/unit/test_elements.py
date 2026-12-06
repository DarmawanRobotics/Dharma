"""Elements: three floats, a time, JSON and stream segments."""

from __future__ import annotations

import math

import pytest

from dharma_bridge.core.elements import (
    Segment,
    decode_json,
    decode_time,
    decode_triple,
    encode_json,
    encode_time,
    encode_triple,
    join_segments,
    parse_segment,
    split_segments,
)
from dharma_bridge.core.types import SEGMENT_SIZE


def test_triple():
    data = encode_triple(0.5, -0.25, 1.0)
    assert data.hex() == '0000003f000080be0000803f'
    assert decode_triple(data) == (0.5, -0.25, 1.0)
    assert decode_triple(data[:-1]) is None
    assert decode_triple(data + b'\x00') is None


def test_triple_keeps_non_finite_values_for_the_caller():
    values = decode_triple(encode_triple(math.nan, math.inf, 0.0))
    assert math.isnan(values[0]) and math.isinf(values[1])


def test_time():
    assert encode_time(1796342400123).hex() == '7bc4593ea2010000'
    assert decode_time(encode_time(2**64 - 1)) == 2**64 - 1
    assert decode_time(b'\x00' * 7) is None


def test_json_is_compact_and_utf8():
    assert encode_json({'id': 41, 'msg': 'é'}) == '{"id":41,"msg":"é"}'.encode()


def test_json_decode_takes_objects_only():
    assert decode_json(b'{"a": 1}') == {'a': 1}
    assert decode_json(b'[1]') is None
    assert decode_json(b'"text"') is None
    assert decode_json(b'{') is None
    assert decode_json(b'\xff{}') is None


def test_json_decode_limit():
    big = encode_json({'k': 'x' * 100})
    assert decode_json(big, limit=len(big)) is not None
    assert decode_json(big, limit=len(big) - 1) is None


def test_segment_round_trip():
    seg = Segment(9, 1, 3, b'abc')
    assert seg.encode().hex() == '0900000001000300616263'
    assert parse_segment(seg.encode()) == seg


@pytest.mark.parametrize(
    'data',
    [
        b'\x00' * 7,  # shorter than the head
        Segment(1, 0, 0, b'').encode(),  # no segments
        Segment(1, 3, 3, b'').encode(),  # index past the count
        Segment(1, 0, 1, bytes(SEGMENT_SIZE + 1)).encode(),  # too long
    ],
)
def test_segment_rejects(data):
    assert parse_segment(data) is None


def test_split_and_join():
    payload = bytes(range(256)) * 10
    segments = split_segments(4, payload)
    assert [s.index for s in segments] == [0, 1, 2]
    assert {s.count for s in segments} == {3} and {s.frame for s in segments} == {4}
    assert all(len(s.data) <= SEGMENT_SIZE for s in segments)
    assert join_segments(segments) == payload
    assert join_segments(list(reversed(segments))) == payload


def test_empty_payload_is_one_segment():
    assert split_segments(1, b'') == [Segment(1, 0, 1, b'')]


def test_frame_wraps():
    assert split_segments(2**32 + 5, b'x')[0].frame == 5


def test_join_needs_one_whole_frame():
    segments = split_segments(4, bytes(3000))
    assert join_segments(segments[:2]) is None
    assert join_segments([*segments[:2], Segment(5, 2, 3, b'')]) is None
    assert join_segments([*segments, segments[0]]) is None
    assert join_segments([]) is None


def test_vector_picture(vectors):
    """Check 7: the three camera segments make the picture."""
    from dharma_bridge.core.asdu import parse_asdu

    entries = [e for e in vectors['from_robot'] if e['name'].startswith('M_CF_NA_1')]
    segments = [parse_segment(parse_asdu(bytes.fromhex(e['asdu'])).element) for e in entries]
    for entry, seg in zip(entries, segments):
        assert (seg.frame, seg.index, seg.count) == tuple(
            entry[k] for k in ('frame', 'index', 'count')
        )
    assert join_segments(segments) == bytes.fromhex(vectors['picture'])
    assert split_segments(9, bytes.fromhex(vectors['picture'])) == segments


def test_vector_handheld_elements(vectors):
    from dharma_bridge.core.asdu import parse_asdu

    for entry in vectors['from_handheld']:
        element = parse_asdu(bytes.fromhex(entry['asdu'])).element
        if 'values' in entry:
            assert list(decode_triple(element)) == entry['values']
        if 'time' in entry:
            assert decode_time(element) == entry['time']
        if 'json' in entry:
            assert decode_json(element) == entry['json']
    for entry in vectors['from_robot']:
        if 'time' in entry:
            element = parse_asdu(bytes.fromhex(entry['asdu'])).element
            assert element == encode_time(entry['time'])
