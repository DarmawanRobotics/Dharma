from __future__ import annotations

import zlib

import numpy as np
import yaml

from dharma_utils.io import encode_map, write_bytes_atomic


def test_encode_map_writes_a_trinary_pgm_and_its_yaml():
    data = np.array([[0, 100, -1], [10, 70, 40]], dtype=np.int8)  # row 0 at the bottom
    pgm, text = encode_map(data, 0.05, (1.0, -2.0, 0.0), 'test 0.050 m/pix')
    assert pgm.startswith(b'P5\n# test 0.050 m/pix\n3 2\n255\n')
    pixels = np.frombuffer(pgm[-6:], dtype=np.uint8).reshape(2, 3)
    assert pixels.tolist() == [[254, 0, 205], [254, 0, 205]]  # top row first
    meta = yaml.safe_load(text)
    assert meta['image'] == 'map.pgm' and meta['mode'] == 'trinary'
    assert meta['origin'] == [1.0, -2.0, 0.0] and meta['resolution'] == 0.05
    assert meta['image_size'] == [3, 2] and meta['image_crc32'] == zlib.crc32(pgm)
    assert (meta['occupied_thresh'], meta['free_thresh']) == (0.65, 0.196)


def test_write_bytes_atomic_replaces_the_file(tmp_path):
    path = tmp_path / 'site' / 'map.pgm'
    write_bytes_atomic(str(path), b'one')
    write_bytes_atomic(str(path), b'two')
    assert path.read_bytes() == b'two'
    assert [p.name for p in path.parent.iterdir()] == ['map.pgm']
