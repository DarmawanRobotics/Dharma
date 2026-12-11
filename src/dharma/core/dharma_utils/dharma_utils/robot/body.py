"""Parts beyond the footprint box: the robot to the self filter, occluders and motion checks."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from dharma_utils.config import param

BOX_VALUES = 6  # x_min, x_max, y_min, y_max, z_min, z_max


@dataclass(frozen=True)
class Body:
    """Rigid parts outside or above the footprint box: LiDAR guards, bumpers, a mast, actuators."""

    boxes: tuple[float, ...] = param(
        (),
        live=False,
        unit='m',
        doc='six values per part: x_min x_max y_min y_max (base_link) z_min z_max (above floor)',
    )

    def parts(self) -> np.ndarray:
        """Return the parts as (N, 6) rows x_min, x_max, y_min, y_max, z_min, z_max."""
        return np.asarray(self.boxes, dtype=float).reshape(-1, BOX_VALUES)

    def xy(self) -> tuple[float, ...]:
        """Return the parts in the floor plane, x_min x_max y_min y_max each (malformed: ())."""
        if len(self.boxes) % BOX_VALUES:
            return ()
        return tuple(float(v) for v in self.parts()[:, :4].ravel())

    def contains(self, xyz: np.ndarray, base_height: float, margin: float = 0.0) -> np.ndarray:
        """Return True for (N, 3) base_link points inside a part grown by margin."""
        xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
        inside = np.zeros(len(xyz), dtype=bool)
        parts = self.parts()
        if not len(parts):
            return inside
        # Only the points within the box around every part are tested part by part: a 98k point
        # cloud has a few thousand there (lidar_sector_node, RK3588). Rounding: 1 um more.
        lo = parts[:, 0::2].min(axis=0) - margin - 1e-6
        hi = parts[:, 1::2].max(axis=0) + margin + 1e-6
        lo[2], hi[2] = lo[2] - base_height, hi[2] - base_height  # heights -> base_link z
        first, *rest = np.argsort(hi - lo)  # the narrowest span first
        near = np.flatnonzero((xyz[:, first] >= lo[first]) & (xyz[:, first] <= hi[first]))
        for axis in rest:
            v = xyz[near, axis]
            near = near[(v >= lo[axis]) & (v <= hi[axis])]
        x, y, z = xyz[near, 0], xyz[near, 1], xyz[near, 2] + base_height
        hit = np.zeros(len(near), dtype=bool)
        for x0, x1, y0, y1, z0, z1 in parts:
            hit |= (
                (x >= x0 - margin)
                & (x <= x1 + margin)
                & (y >= y0 - margin)
                & (y <= y1 + margin)
                & (z >= z0 - margin)
                & (z <= z1 + margin)
            )
        inside[near] = hit
        return inside

    def validate(self) -> list[str]:
        """Return the boxes that are malformed."""
        if len(self.boxes) % BOX_VALUES:
            return [f'boxes: {len(self.boxes)} values, not a multiple of {BOX_VALUES}']
        bad = [i for i, p in enumerate(self.parts()) if not (p[0::2] < p[1::2]).all()]
        return [f'boxes: part {i} needs each min below its max' for i in bad]
