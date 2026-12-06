"""Streams: frame counter, segment ASDUs, lidar packing and the route JSON."""

from __future__ import annotations

import json
import math
import struct

from dharma_bridge.core.elements import join_segments, parse_segment
from dharma_bridge.core.streams import (
    FrameCounter,
    lidar_payload,
    route_payload,
    stream_asdus,
)
from dharma_bridge.core.types import Cause, TypeId


def test_frame_counter_wraps():
    frames = FrameCounter(start=2**32 - 1)
    assert frames.next() == 0
    assert frames.next() == 1


def test_stream_asdus_carry_one_frame():
    payload = bytes(3000)
    asdus = stream_asdus(TypeId.M_RP_NA_1, 4, payload, Cause.REQUEST)
    assert {a.type for a in asdus} == {TypeId.M_RP_NA_1}
    assert {a.cause for a in asdus} == {Cause.REQUEST}
    assert join_segments([parse_segment(a.element) for a in asdus]) == payload


def test_lidar_payload_centimetres_int16():
    data = lidar_payload([(1.0, -0.5, 0.25), (400.0, 0.0, 0.0), (math.nan, 0.0, 0.0)], 10)
    assert struct.unpack('<6h', data) == (100, -50, 25, 32767, 0, 0)


def test_lidar_payload_keeps_at_most_max_points():
    points = [(i * 0.01, 0.0, 0.0) for i in range(100)]
    assert len(lidar_payload(points, 10)) == 10 * 6


def test_route_payload():
    data = route_payload([(1.23456, 2.0, 0.0), (3.0, 4.0, 5.0)], 600)
    assert json.loads(data) == {'t': 'route', 'points': [[1.235, 2.0, 0.0], [3.0, 4.0, 5.0]]}


def test_route_payload_thins_but_keeps_stops_and_ends():
    points = [(float(i), 0.0, 3.0 if i == 501 else 0.0) for i in range(1000)]
    kept = json.loads(route_payload(points, 100))['points']
    assert len(kept) <= 100
    assert kept[0][0] == 0.0 and kept[-1][0] == 999.0
    assert [501.0, 0.0, 3.0] in kept


def test_empty_route():
    assert json.loads(route_payload([], 600)) == {'t': 'route', 'points': []}
