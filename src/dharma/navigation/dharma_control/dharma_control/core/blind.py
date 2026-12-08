"""AUTO with sectors without data: the braking arc may not take the body into them."""

from __future__ import annotations

import math

import numpy as np

from dharma_control.core.command import Command
from dharma_control.core.scan import ScanView
from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety import UNSEEN_STEP_M, brakes_into, unseen_points

EPS = 1e-6


def sees_nothing(view: ScanView) -> bool:
    """Return True when no sector of a blind view is known to have data."""
    angles = view.blocked_angles
    if angles.size == 0:
        return True
    if view.sectors:  # a scan short of a full circle by less than a sector counts as full
        return angles.size >= view.sectors
    return angles.size * view.sector_width >= 2.0 * math.pi - 1e-6


def unseen_rays(view: ScanView) -> np.ndarray:
    """Return the ray angles (rad) through the centre and both edges of every unseen sector."""
    # as the follower's SectorScanData.unseen_angles, so it refuses whatever the field refuses
    edges = np.array([-0.5, 0.0, 0.5]) * view.sector_width
    return (view.blocked_angles[:, None] + edges[None, :]).ravel()


def enters(footprint: Footprint, limits: Limits, cmd: Command, view: ScanView, margin: float):
    """Return True when braking from cmd on its arc takes the body into an unseen sector."""
    # the side that leads the translation may not enter one at all; elsewhere a turn may swing
    # the body into one by margin (m)
    v, w = cmd.speed, abs(cmd.wz)
    if v <= EPS and w <= EPS:
        return False
    horizon = limits.reaction_time + 0.5 * max(v / limits.max_decel, w / limits.max_yaw_accel)
    reach = (v + w * footprint.circumscribed_radius) * horizon + UNSEEN_STEP_M
    points = unseen_points(footprint, unseen_rays(view), reach)
    return brakes_into(footprint, limits, cmd, points, margin)
