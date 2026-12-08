"""Occupancy maps in the map_server format: a trinary PGM image and its YAML."""

from __future__ import annotations

import zlib

import numpy as np
import yaml

MAP_IMAGE = 'map.pgm'
PIXEL_OCCUPIED, PIXEL_FREE, PIXEL_UNKNOWN = 0, 254, 205  # map_server trinary shades
OCCUPIED_THRESH, FREE_THRESH = 0.65, 0.25  # occupancy written as occupied / free
YAML_FREE_THRESH = 0.196  # below the unknown shade (205): unknown stays unknown in map_server


def encode_pgm(image: np.ndarray, comment: str = '') -> bytes:
    """Encode uint8 rows top first as a binary PGM (P5)."""
    image = np.ascontiguousarray(image, dtype=np.uint8)
    height, width = image.shape
    header = b'P5\n'
    if comment:
        header += f'# {comment}\n'.encode()
    header += f'{width} {height}\n255\n'.encode()
    return header + image.tobytes()


def occupancy_to_image(data: np.ndarray) -> np.ndarray:
    """Convert OccupancyGrid values (row 0 at the bottom) to a trinary image (rows top first)."""
    data = np.asarray(data, dtype=np.int16)
    image = np.full(data.shape, PIXEL_UNKNOWN, dtype=np.uint8)
    known = data >= 0
    image[known & (data >= OCCUPIED_THRESH * 100.0)] = PIXEL_OCCUPIED
    image[known & (data <= FREE_THRESH * 100.0)] = PIXEL_FREE
    return np.flipud(image)


def encode_map(
    data: np.ndarray, resolution: float, origin: tuple, comment: str = '', image: str = MAP_IMAGE
) -> tuple[bytes, str]:
    """Return (PGM bytes, YAML text) of an occupancy grid; origin is (x, y, yaw) in the map."""
    pixels = occupancy_to_image(data)
    pgm = encode_pgm(pixels, comment)
    meta = {
        'image': image,
        'mode': 'trinary',
        'resolution': float(resolution),
        'origin': [float(v) for v in origin],
        'negate': 0,
        'occupied_thresh': OCCUPIED_THRESH,
        'free_thresh': YAML_FREE_THRESH,
        'image_size': [int(pixels.shape[1]), int(pixels.shape[0])],
        'image_crc32': zlib.crc32(pgm),
    }
    return pgm, yaml.safe_dump(meta, default_flow_style=None, sort_keys=False)
