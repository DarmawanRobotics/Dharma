"""The trial site's map from a Gazebo world: its static boxes and cylinders, rasterized (pure)."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np

from dharma_utils.io import SiteLayout, encode_map, write_bytes_atomic, write_text_atomic

FREE, OCCUPIED, UNKNOWN = 0, 100, -1
RESOLUTION = 0.05  # m per cell, as the mapping writes them
MARGIN = 0.5  # m of unknown around the static geometry


def _pose(element) -> np.ndarray:
    """Return the 4x4 of an SDF <pose> child (identity without one)."""
    node = element.find('pose')
    values = [float(v) for v in node.text.split()] if node is not None and node.text else []
    x, y, z, roll, pitch, yaw = (values + [0.0] * 6)[:6]
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))  # fmt: skip
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]  # fmt: skip
    m[:3, 3] = (x, y, z)
    return m


def _corners(geometry, frame: np.ndarray) -> np.ndarray | None:
    """Return the world xy of points on a box or cylinder (None: another geometry)."""
    box, cylinder = geometry.find('box'), geometry.find('cylinder')
    if box is not None:
        sx, sy, sz = (float(v) / 2.0 for v in box.find('size').text.split())
        local = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    elif cylinder is not None:
        r = float(cylinder.find('radius').text)
        h = float(cylinder.find('length').text) / 2.0
        a = np.linspace(0.0, 2.0 * math.pi, 24, endpoint=False)
        ring = np.column_stack((r * np.cos(a), r * np.sin(a)))
        local = np.vstack([np.column_stack((ring, np.full(len(a), z))) for z in (-h, h)])
    else:
        return None
    return (local @ frame[:3, :3].T + frame[:3, 3])[:, :2]


def static_footprints(sdf_text: str) -> list[np.ndarray]:
    """Return the convex footprints (world xy points) of every static model's collisions."""
    world = ET.fromstring(sdf_text).find('world')
    out = []
    for model in world.findall('model'):
        if (model.findtext('static') or '').strip() != 'true':
            continue
        base = _pose(model)
        for link in model.findall('link'):
            frame = base @ _pose(link)
            for collision in link.findall('collision'):
                pts = _corners(collision.find('geometry'), frame @ _pose(collision))
                if pts is not None:
                    out.append(pts)
    return out


def _inside_hull(cx: np.ndarray, cy: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Return the cells inside the convex hull of pts (any order)."""
    centre = pts.mean(axis=0)
    order = np.argsort(np.arctan2(pts[:, 1] - centre[1], pts[:, 0] - centre[0]))
    hull = pts[order]
    inside = np.ones(cx.shape, dtype=bool)
    for a, b in zip(hull, np.roll(hull, -1, axis=0)):
        cross = (b[0] - a[0]) * (cy - a[1]) - (b[1] - a[1]) * (cx - a[0])
        inside &= cross >= -1e-9
    return inside


def rasterize(footprints: list[np.ndarray], origin: tuple[float, float]):
    """Return (x0, y0, data) of the map frame (world minus origin): static cells occupied."""
    allpts = np.vstack(footprints) - np.asarray(origin)
    lo, hi = allpts.min(axis=0) - MARGIN, allpts.max(axis=0) + MARGIN
    width, height = (np.ceil((hi - lo) / RESOLUTION)).astype(int)
    cols, rows = np.meshgrid(np.arange(width), np.arange(height))
    cx, cy = lo[0] + (cols + 0.5) * RESOLUTION, lo[1] + (rows + 0.5) * RESOLUTION
    data = np.full((height, width), FREE, dtype=np.int8)
    for pts in footprints:
        p = pts - np.asarray(origin)
        near = (cx >= p[:, 0].min() - RESOLUTION) & (cx <= p[:, 0].max() + RESOLUTION)
        near &= (cy >= p[:, 1].min() - RESOLUTION) & (cy <= p[:, 1].max() + RESOLUTION)
        if near.any():
            data[near] = np.where(_inside_hull(cx[near], cy[near], p), OCCUPIED, data[near])
    return float(lo[0]), float(lo[1]), data


def write_map(sdf_path: str, sites_dir: str, site: str, origin: tuple[float, float]) -> str:
    """Write the site's map.pgm and map.yaml from the world (kept when there already)."""
    layout = SiteLayout(sites_dir, site)
    with open(sdf_path) as f:
        x0, y0, data = rasterize(static_footprints(f.read()), origin)
    pgm, text = encode_map(data, RESOLUTION, (x0, y0, 0.0), f'dharma_gz {RESOLUTION:.3f} m/pix')
    write_bytes_atomic(layout.map_image, pgm)
    write_text_atomic(layout.map_yaml, text)
    return layout.map_yaml
