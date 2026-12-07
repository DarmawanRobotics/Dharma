"""Hand packer of Livox CustomMsg bytes (XCDR1), shared by the unit and node tests."""

from __future__ import annotations

import struct

import numpy as np


def pad(buf: bytearray, size: int):
    """Pad buf with zeros to a multiple of size (offsets from the end of the 4-byte header)."""
    buf.extend(b'\x00' * (-(len(buf) - 4) % size))


def pack(
    points,
    frame_id: str = 'livox_frame',
    sec: int = 12,
    nanosec: int = 34,
    tags=None,
    big_endian: bool = False,
) -> bytes:
    """Serialize a CustomMsg by hand, the way rmw_fastrtps / rmw_cyclonedds do."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    tags = np.zeros(len(points), dtype=np.uint8) if tags is None else np.asarray(tags, np.uint8)
    o = '>' if big_endian else '<'
    name = frame_id.encode() + b'\x00'
    buf = bytearray(b'\x00\x00\x00\x00' if big_endian else b'\x00\x01\x00\x00')
    buf += struct.pack(f'{o}iII', sec, nanosec, len(name)) + name
    pad(buf, 8)
    buf += struct.pack(f'{o}Q', 42)
    buf += struct.pack(f'{o}IB3x', len(points), 1)
    buf += struct.pack(f'{o}I', len(points))
    if len(tags) != len(points):
        raise ValueError(f'{len(tags)} tags for {len(points)} points')
    for i, ((x, y, z), tag) in enumerate(zip(points, tags)):
        pad(buf, 4)
        buf += struct.pack(f'{o}IfffBBB', i, x, y, z, 5, int(tag), 1)
    return bytes(buf)
