"""Read a serialized Livox CustomMsg from its CDR bytes, without per-point objects."""

from __future__ import annotations

from dataclasses import dataclass
import struct

import numpy as np

# XCDR1 after a 4-byte encapsulation header: header (sec, nanosec, frame_id), uint64 timebase,
# uint32 point_num, uint8 lidar_id, uint8[3], then CustomPoints of uint32 offset_time,
# float32 x y z, uint8 reflectivity tag line, 20 bytes apart. Tag bits 0-1 adhesion, 2-3 rain /
# fog / dust, 4-5 other: 0 high confidence, 1 medium, 2 low, 3 reserved (kept: the safe side).
ENCAPSULATIONS = {b'\x00\x00': '>', b'\x00\x01': '<'}
POINT_STRIDE = 20
POINT_SIZE = 19
TAG_OFFSET = 17
MAX_FRAME_ID = 256
TAG_FIELDS = {'adhesion': 0, 'particle': 2, 'other': 4}


class LivoxError(ValueError):
    """The bytes are not a usable serialized CustomMsg."""


@dataclass(frozen=True)
class LivoxScan:
    """Header and valid points of one CustomMsg (sensor frame)."""

    sec: int
    nanosec: int
    frame_id: str
    xyz: np.ndarray
    tags: np.ndarray

    @property
    def stamp(self) -> float:
        """Header stamp in seconds."""
        return self.sec + self.nanosec * 1e-9


def _align(offset: int, size: int) -> int:
    """Round offset up to a multiple of size."""
    return (offset + size - 1) // size * size


def _header(body: memoryview, order: str) -> tuple[int, int, str, int, int]:
    """Return (sec, nanosec, frame_id, point count, offset of the first point)."""
    sec, nanosec, name_len = struct.unpack_from(f'{order}iII', body, 0)
    if not 1 <= name_len <= MAX_FRAME_ID or 12 + name_len > len(body):
        raise LivoxError(f'frame_id length {name_len} does not fit')
    raw_name = bytes(body[12 : 12 + name_len])
    if raw_name[-1:] != b'\x00':
        raise LivoxError('frame_id is not terminated')
    try:
        frame_id = raw_name[:-1].decode()
    except UnicodeDecodeError as error:
        raise LivoxError('frame_id is not text') from error
    offset = _align(12 + name_len, 8) + 8  # uint64 timebase
    offset = _align(offset + 4 + 1 + 3, 4)  # point_num, lidar_id, rsvd
    (count,) = struct.unpack_from(f'{order}I', body, offset)
    return sec, nanosec, frame_id, count, offset + 4


def parse_custom_msg(data: bytes) -> LivoxScan:
    """Return stamp, frame and valid points of a serialized CustomMsg; raise LivoxError."""
    buf = memoryview(data)
    if len(buf) < 4 or bytes(buf[:2]) not in ENCAPSULATIONS:
        raise LivoxError('not an XCDR1 buffer')
    order = ENCAPSULATIONS[bytes(buf[:2])]
    body = buf[4:]
    try:
        sec, nanosec, frame_id, count, offset = _header(body, order)
    except struct.error as error:
        raise LivoxError(f'truncated header ({len(buf)} bytes)') from error
    if count and offset + (count - 1) * POINT_STRIDE + POINT_SIZE > len(body):
        raise LivoxError(f'{count} points do not fit in {len(buf)} bytes')
    if count == 0:
        empty = np.empty((0, 3), np.float32)
        return LivoxScan(sec, nanosec, frame_id, empty, np.empty(0, np.uint8))
    xyz = np.ndarray(
        (count, 3), dtype=f'{order}f4', buffer=body, offset=offset + 4, strides=(POINT_STRIDE, 4)
    )
    tags = np.ndarray(
        (count,), dtype=np.uint8, buffer=body, offset=offset + TAG_OFFSET, strides=(POINT_STRIDE,)
    )
    with np.errstate(invalid='ignore'):  # numpy < 1.15 warns on NaN comparisons
        keep = np.isfinite(xyz).all(axis=1) & (xyz != 0.0).any(axis=1)
    return LivoxScan(sec, nanosec, frame_id, xyz[keep].astype(np.float32), tags[keep].copy())


def noise_mask(tags: np.ndarray, fields: tuple[str, ...], level: int = 2) -> np.ndarray:
    """Return True for points with a selected tag field at confidence >= level."""
    tags = np.asarray(tags, dtype=np.uint8)
    noisy = np.zeros(tags.shape, dtype=bool)
    for name in fields:
        value = (tags >> TAG_FIELDS[name]) & 0b11
        noisy |= (value >= level) & (value <= 2)
    return noisy
