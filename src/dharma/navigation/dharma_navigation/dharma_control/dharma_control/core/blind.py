"""AUTO with sectors without data: the braking arc may not take the body into them."""

from __future__ import annotations

from dataclasses import replace
import math

import numpy as np

from dharma_control.core.arc import arc_poses
from dharma_control.core.command import Command
from dharma_control.core.scan import ScanView
from dharma_control.core.sweep import swept_clearance
from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety import ALLOWANCE_M

EPS = 1e-6
GAP_M = ALLOWANCE_M + 0.01  # unseen points start this far beyond the body (as the follower's)
STEP_M = 0.05  # between the unseen points along a ray
ARC_STEPS = 24  # poses checked along the braking arc
LEAD_M = GAP_M + STEP_M  # a slow translation is checked straight at least this far


def sees_nothing(view: ScanView) -> bool:
    """Return True when no sector of a blind view is known to have data."""
    angles = view.blocked_angles
    if angles.size == 0:
        return True
    if view.sectors:  # a scan short of a full circle by less than a sector counts as full
        return angles.size >= view.sectors
    return angles.size * view.sector_width >= 2.0 * math.pi - 1e-6


def body_edge(footprint: Footprint, angles: np.ndarray) -> np.ndarray:
    """Return the distance (m) from base_link to the footprint edge along every angle."""
    c, s = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore'):
        along = np.where(c > 0.0, footprint.front, footprint.rear) / np.abs(c)
        beside = footprint.half_width / np.abs(s)
    return np.minimum(along, beside)


def unseen_points(footprint: Footprint, view: ScanView, reach: float) -> np.ndarray:
    """Return points (robot frame) from just beyond the body edge to reach in unseen sectors."""
    # built as the follower builds them (dharma_navigation SectorScanData.view): from the edge of
    # the body grown by GAP_M, so the follower refuses whatever motion the field refuses
    edges = np.array([-0.5, 0.0, 0.5]) * view.sector_width
    rays = (view.blocked_angles[:, None] + edges[None, :]).ravel()
    grown = replace(footprint, front=footprint.front + GAP_M, rear=footprint.rear + GAP_M,
                    half_width=footprint.half_width + GAP_M)  # fmt: skip
    steps = np.arange(0.0, reach + STEP_M, STEP_M)
    radii = body_edge(grown, rays)[:, None] + steps[None, :]
    a = np.broadcast_to(rays[:, None], radii.shape)
    return np.column_stack(((radii * np.cos(a)).ravel(), (radii * np.sin(a)).ravel()))


def enters(footprint: Footprint, limits: Limits, cmd: Command, view: ScanView, margin: float):
    """Return True when braking from cmd on its arc takes the body into an unseen sector."""
    # the side that leads the translation may not enter one at all; elsewhere a turn may swing
    # the body into one by margin (m)
    v, w = cmd.speed, abs(cmd.wz)
    if v <= EPS and w <= EPS:
        return False
    horizon = limits.reaction_time + 0.5 * max(v / limits.max_decel, w / limits.max_yaw_accel)
    reach = (v + w * footprint.circumscribed_radius) * horizon + STEP_M
    points = unseen_points(footprint, view, reach)
    poses = arc_poses(cmd, np.linspace(horizon / ARC_STEPS, horizon, ARC_STEPS))
    heading = np.array([cmd.vx, cmd.vy]) if v > EPS else np.zeros(2)
    for x, y, yaw in poses:
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = points[:, 0] - x, points[:, 1] - y
        local = np.column_stack((c * dx + s * dy, -s * dx + c * dy))
        inside = footprint.contains(local)
        leading = local @ heading > 1e-9
        if np.any(inside & leading) or np.any(footprint.contains(local, -margin)):
            return True
    # the unseen points start GAP_M beyond the body: a command braking within it would creep into
    # them without end, so its translation is also checked straight over at least LEAD_M
    if 0.0 < v * horizon < LEAD_M:
        return swept_clearance(footprint, cmd.vx / v, cmd.vy / v, points) <= LEAD_M
    return False
