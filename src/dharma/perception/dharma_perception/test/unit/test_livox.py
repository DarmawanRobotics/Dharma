"""Livox CustomMsg CDR parsing: documented layout, malformed buffers (fuzz) and tag-bit noise."""

from __future__ import annotations

import struct

from livox_pack import pack
import numpy as np
import pytest

from dharma_perception.inputs.livox_custom import (
    LivoxError,
    LivoxScan,
    noise_mask,
    parse_custom_msg,
)
from dharma_utils.math import default_rng

POINTS = np.array(
    [[1.0, 2.0, 3.0], [0.0, 0.0, 0.0], [-4.5, 0.25, -0.5], [np.nan, 1.0, 1.0], [7.0, -8.0, 0.1]],
    dtype=np.float32,
)
VALID = POINTS[[0, 2, 4]]


def test_packer_matches_the_documented_layout():
    """Byte offsets of a two-point message, worked out by hand from the message definition."""
    data = pack([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], 'livox_frame', sec=7, nanosec=9, tags=[3, 16])
    body = data[4:]
    assert data[:4] == b'\x00\x01\x00\x00'
    assert struct.unpack_from('<iII', body, 0) == (7, 9, 12)  # 'livox_frame' + NUL
    assert body[12:24] == b'livox_frame\x00'
    assert struct.unpack_from('<Q', body, 24) == (42,)  # timebase aligned to 8 at 24
    assert struct.unpack_from('<IB', body, 32) == (2, 1)  # point_num, lidar_id
    assert struct.unpack_from('<I', body, 40) == (2,)  # sequence length
    assert struct.unpack_from('<IfffBBB', body, 44) == (0, 1.0, 2.0, 3.0, 5, 3, 1)
    assert struct.unpack_from('<IfffBBB', body, 64) == (1, 4.0, 5.0, 6.0, 5, 16, 1)  # stride 20
    assert len(body) == 64 + 19


def test_header_points_and_tags():
    """Stamp, frame, points and tags come back; points at the origin or with NaN are dropped."""
    scan = parse_custom_msg(pack(POINTS, tags=[1, 2, 3, 4, 5]))
    assert isinstance(scan, LivoxScan)
    assert (scan.sec, scan.nanosec, scan.frame_id) == (12, 34, 'livox_frame')
    assert scan.stamp == pytest.approx(12.000000034)
    assert scan.xyz.dtype == np.float32 and scan.xyz.shape == (3, 3)
    np.testing.assert_array_equal(scan.xyz, VALID)
    assert scan.tags.tolist() == [1, 3, 5]


def test_big_endian_buffers_parse_too():
    """XCDR1 big endian (encapsulation 0x0000) is read with the other byte order."""
    scan = parse_custom_msg(pack(POINTS, big_endian=True))
    np.testing.assert_array_equal(scan.xyz, VALID)


@pytest.mark.parametrize('frame_id', ['a', 'abc', 'abcd', 'lidar_frame_x', 'x' * 8])
def test_frame_name_length_moves_the_alignment(frame_id):
    """Every frame_id length lands the uint64 timebase and the points on their alignment."""
    scan = parse_custom_msg(pack(POINTS, frame_id))
    assert scan.frame_id == frame_id
    np.testing.assert_array_equal(scan.xyz, VALID)


def test_empty_cloud():
    """A scan without points parses to an empty Nx3 array."""
    scan = parse_custom_msg(pack(POINTS[:0]))
    assert scan.xyz.shape == (0, 3) and scan.tags.shape == (0,)


@pytest.mark.parametrize(
    'data',
    [
        b'',
        b'\x00\x01',
        b'\x01\x01\x00\x00' + pack(POINTS)[4:],
        pack(POINTS)[:-5],
        pack(POINTS)[:30],
        pack(POINTS)[:10],
    ],
)
def test_broken_buffers_are_refused(data):
    """Wrong encapsulation or a truncated buffer raises LivoxError instead of returning garbage."""
    with pytest.raises(LivoxError):
        parse_custom_msg(data)


def test_huge_point_count_is_refused():
    """A corrupted point count never allocates or reads past the buffer."""
    data = bytearray(pack(POINTS))
    struct.pack_into('<I', data, 4 + 40, 0xFFFFFFFF)
    with pytest.raises(LivoxError):
        parse_custom_msg(bytes(data))


def test_frame_id_length_out_of_range_is_refused():
    """A frame_id length beyond the buffer or without NUL is refused."""
    data = bytearray(pack(POINTS))
    struct.pack_into('<I', data, 4 + 8, 100000)
    with pytest.raises(LivoxError):
        parse_custom_msg(bytes(data))
    data = bytearray(pack(POINTS))
    data[4 + 23] = ord('x')  # overwrite the NUL of 'livox_frame'
    with pytest.raises(LivoxError):
        parse_custom_msg(bytes(data))


def test_fuzz_never_raises_anything_else():
    """Random truncations, byte flips and noise give a LivoxScan or LivoxError, nothing else."""
    rng = default_rng(7)
    good = pack(rng.uniform(-5, 5, (40, 3)).astype(np.float32))
    for _ in range(3000):
        data = bytearray(good)
        mode = rng.integers(3)
        if mode == 0:
            data = data[: rng.integers(len(data))]
        elif mode == 1:
            for i in rng.integers(0, len(data), rng.integers(1, 8)):
                data[i] = rng.integers(256)
        else:
            data = bytearray(rng.integers(0, 256, rng.integers(0, 200)).astype(np.uint8).tobytes())
            data[:2] = b'\x00\x01'
        try:
            scan = parse_custom_msg(bytes(data))
        except LivoxError:
            continue
        assert scan.xyz.shape[1] == 3 and len(scan.tags) == len(scan.xyz)
        assert np.isfinite(scan.xyz).all()


def test_noise_mask_selects_fields_and_levels():
    """Low confidence in a selected field is noise; medium only at level 1; reserved is kept."""
    tags = np.array([0b00, 0b10, 0b01, 0b11, 0b1000, 0b100000, 0b10_00_00, 0b0100], np.uint8)
    adhesion = noise_mask(tags, ('adhesion',))
    assert adhesion.tolist() == [False, True, False, False, False, False, False, False]
    both = noise_mask(tags, ('adhesion', 'particle'))
    assert both.tolist() == [False, True, False, False, True, False, False, False]
    medium = noise_mask(tags, ('adhesion', 'particle'), level=1)
    assert medium.tolist() == [False, True, True, False, True, False, False, True]
    assert noise_mask(tags, ('other',)).tolist()[5:7] == [True, True]
    assert not noise_mask(tags, ()).any()


def test_matches_rosbags_serializer():
    """Parity with an independent CDR serializer (skipped when rosbags is not installed)."""
    typesys = pytest.importorskip('rosbags.typesys')
    store = typesys.get_typestore(typesys.Stores.ROS2_HUMBLE)
    store.register(
        {
            **typesys.get_types_from_msg(
                'uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\n'
                'uint8 reflectivity\nuint8 tag\nuint8 line',
                'livox_ros_driver2/msg/CustomPoint',
            ),
            **typesys.get_types_from_msg(
                'std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\n'
                'uint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points',
                'livox_ros_driver2/msg/CustomMsg',
            ),
        }
    )
    t = store.types
    points = [
        t['livox_ros_driver2/msg/CustomPoint'](
            offset_time=i, x=float(x), y=float(y), z=float(z), reflectivity=5, tag=0, line=1
        )
        for i, (x, y, z) in enumerate(POINTS)
    ]
    header = t['std_msgs/msg/Header'](
        stamp=t['builtin_interfaces/msg/Time'](sec=1700000000, nanosec=999), frame_id='livox_frame'
    )
    msg = t['livox_ros_driver2/msg/CustomMsg'](
        header=header,
        timebase=42,
        point_num=len(points),
        lidar_id=1,
        rsvd=np.zeros(3, dtype=np.uint8),
        points=points,
    )
    data = bytes(store.serialize_cdr(msg, 'livox_ros_driver2/msg/CustomMsg'))
    assert data == pack(POINTS, sec=1700000000, nanosec=999)
