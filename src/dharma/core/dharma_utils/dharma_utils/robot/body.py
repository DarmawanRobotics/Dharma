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
        z = xyz[:, 2] + base_height
        for x0, x1, y0, y1, z0, z1 in self.parts():
            inside |= (
                (xyz[:, 0] >= x0 - margin)
                & (xyz[:, 0] <= x1 + margin)
                & (xyz[:, 1] >= y0 - margin)
                & (xyz[:, 1] <= y1 + margin)
                & (z >= z0 - margin)
                & (z <= z1 + margin)
            )
        return inside

    def validate(self) -> list[str]:
        """Return the boxes that are malformed."""
        if len(self.boxes) % BOX_VALUES:
            return [f'boxes: {len(self.boxes)} values, not a multiple of {BOX_VALUES}']
        bad = [i for i, p in enumerate(self.parts()) if not (p[0::2] < p[1::2]).all()]
        return [f'boxes: part {i} needs each min below its max' for i in bad]
