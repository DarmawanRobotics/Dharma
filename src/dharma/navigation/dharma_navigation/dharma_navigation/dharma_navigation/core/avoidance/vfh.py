"""Simplified vector field histogram: turn toward the free gap nearest straight ahead."""

from dataclasses import dataclass
import math

import numpy as np

from dharma_navigation.core.avoidance.base import POLICIES, AvoidanceOut, AvoidancePolicy
from dharma_utils.config import param


@dataclass(frozen=True)
class VfhConfig:
    """Parameters of the VFH policy."""

    min_gap_width_deg: float = param(
        20.0, min=1.0, max=180.0, unit='deg', doc='narrowest passable gap'
    )
    steering_gain: float = param(1.0, min=0.0, max=5.0, doc='fraction of the gap heading taken')
    velocity_gain: float = param(1.0, min=0.0, max=10.0, doc='slow-down per unit frontal danger')


def runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """Return (start, end) index pairs of the runs of True in a mask."""
    padded = np.concatenate(([False], mask, [False])).astype(np.int8)
    edges = np.flatnonzero(np.diff(padded))
    return [(int(a), int(b) - 1) for a, b in zip(edges[::2], edges[1::2], strict=True)]


@POLICIES.register('vfh')
class VfhAvoidance(AvoidancePolicy):
    """Only when the frontal cone is blocked, aim at the nearest edge of a wide enough gap."""

    Config = VfhConfig

    def compute(self, angles, ranges, scan) -> AvoidanceOut:
        """Return the raw output."""
        cfg = self.config
        cone = self.in_cone(angles)
        blocked = ranges < self.shared.safe_distance
        frontal = float(self.danger(ranges)[cone].max()) if cone.any() else 0.0
        scale = max(0.0, 1.0 - cfg.velocity_gain * frontal)
        if not np.any(blocked & cone):
            return AvoidanceOut(velocity_scale=scale)
        inc = abs(scan.angle_increment)
        need = max(1, int(math.radians(cfg.min_gap_width_deg) / inc))
        headings = []
        for start, end in runs(~blocked):
            if end - start + 1 < need:
                continue
            lo, hi = angles[start + need // 2], angles[end - need // 2]
            lo, hi = min(lo, hi), max(lo, hi)
            headings.append(0.0 if lo <= 0.0 <= hi else (lo if abs(lo) < abs(hi) else hi))
        if not headings:
            return AvoidanceOut(velocity_scale=0.0)
        best = min(headings, key=abs)
        return AvoidanceOut(heading_offset=cfg.steering_gain * best, velocity_scale=scale)
