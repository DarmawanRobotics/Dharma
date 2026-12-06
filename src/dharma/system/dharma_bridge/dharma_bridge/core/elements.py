"""Elements: three float32, a uint64 time, a JSON object and stream segments."""

from __future__ import annotations

from dataclasses import dataclass
import json
import struct

from dharma_bridge.core.types import MAX_JSON, SEGMENT_SIZE

TRIPLE = struct.Struct('<fff')
TIME = struct.Struct('<Q')
SEGMENT_HEAD = struct.Struct('<IHH')


def encode_triple(a: float, b: float, c: float) -> bytes:
    """Return three float32 (joystick vx, vy, wz or pan, tilt, zoom)."""
    return TRIPLE.pack(a, b, c)


def decode_triple(data: bytes) -> tuple | None:
    """Return the three floats (not checked for finiteness), or None for another size."""
    if len(data) != TRIPLE.size:
        return None
    return TRIPLE.unpack(data)


def encode_time(ms: int) -> bytes:
    """Return a test time (uint64 milliseconds)."""
    return TIME.pack(ms)


def decode_time(data: bytes) -> int | None:
    """Return the test time, or None for another size."""
    if len(data) != TIME.size:
        return None
    return TIME.unpack(data)[0]


def encode_json(value: dict) -> bytes:
    """Return compact UTF-8 JSON, as the robot sends it."""
    return json.dumps(value, separators=(',', ':'), ensure_ascii=False).encode('utf-8')


def decode_json(data: bytes, limit: int = MAX_JSON) -> dict | None:
    """Return the JSON object, or None when it is too long, not UTF-8 or not an object."""
    if len(data) > limit:
        return None
    try:
        value = json.loads(bytes(data).decode('utf-8'))
    except (UnicodeDecodeError, ValueError):
        return None
    return value if isinstance(value, dict) else None


@dataclass(frozen=True)
class Segment:
    """One piece of a camera frame, lidar scan or route."""

    frame: int
    index: int
    count: int
    data: bytes

    def encode(self) -> bytes:
        """Return the segment element."""
        return SEGMENT_HEAD.pack(self.frame, self.index, self.count) + self.data


def parse_segment(data: bytes) -> Segment | None:
    """Return the segment, or None when its head or size is not valid."""
    if len(data) < SEGMENT_HEAD.size or len(data) > SEGMENT_HEAD.size + SEGMENT_SIZE:
        return None
    frame, index, count = SEGMENT_HEAD.unpack_from(data)
    if count == 0 or index >= count:
        return None
    return Segment(frame, index, count, bytes(data[SEGMENT_HEAD.size :]))


def split_segments(frame: int, payload: bytes) -> list:
    """Cut payload into segments of SEGMENT_SIZE bytes, one frame number (wraps at 2^32)."""
    count = max(1, -(-len(payload) // SEGMENT_SIZE))
    frame &= 0xFFFFFFFF
    return [
        Segment(frame, i, count, bytes(payload[i * SEGMENT_SIZE : (i + 1) * SEGMENT_SIZE]))
        for i in range(count)
    ]


def join_segments(segments: list) -> bytes | None:
    """Return the payload of exactly one whole frame, or None."""
    if not segments:
        return None
    first = segments[0]
    by_index = {s.index: s for s in segments if (s.frame, s.count) == (first.frame, first.count)}
    if len(by_index) != len(segments) or sorted(by_index) != list(range(first.count)):
        return None
    return b''.join(by_index[i].data for i in range(first.count))
