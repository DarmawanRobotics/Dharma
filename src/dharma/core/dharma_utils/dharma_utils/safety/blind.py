"""Directions without data in the safety scan: points beyond the body there, braking into them."""

# The follower's guard and the mux's field (AUTO) refuse a command whose braking arc takes the
# body into a direction the scan has no data for. Both use these functions, so they agree.

from __future__ import annotations

from dataclasses import dataclass, replace
import math

import numpy as np

from dharma_utils.config import param
from dharma_utils.robot import Footprint, Limits
from dharma_utils.safety.sweep import ALLOWANCE_M, swept_clearance

TURN_MARGIN_M = 0.10
UNSEEN_GAP_M = ALLOWANCE_M + 0.01  # unseen points start this far beyond the body edge
UNSEEN_STEP_M = 0.05  # between the unseen points along a ray
LEAD_M = UNSEEN_GAP_M + UNSEEN_STEP_M  # a slow translation is checked straight at least this far
ARC_STEPS = 24  # poses checked along the braking arc
EPS = 1e-6
ARC_EPS = 1e-9


@dataclass(frozen=True)
class BlindConfig:
    """How far a turn may swing the body into directions without data (read-only)."""

    turn_margin_m: float = param(
        TURN_MARGIN_M,
        min=0.0,
        max=0.5,
        unit='m',
        live=False,
        doc='swept corners may enter sectors without data this far; driving into them never',
    )


def body_contains(footprint: Footprint, points: np.ndarray, margin: float = 0.0) -> np.ndarray:
    """Return a mask of points inside the footprint or one of its parts, grown by margin."""
    inside = footprint.contains(points, margin)
    for centre, box in footprint.boxes():
        inside |= box.contains(points - centre, margin)
    return inside


def body_edge(footprint: Footprint, angles: np.ndarray) -> np.ndarray:
    """Return the distance (m) from base_link to the footprint edge along every angle."""
    c, s = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore'):
        along = np.where(c > 0.0, footprint.front, footprint.rear) / np.abs(c)
        beside = footprint.half_width / np.abs(s)
    return np.minimum(along, beside)


def unseen_points(footprint: Footprint, rays: np.ndarray, reach: float) -> np.ndarray:
    """Return points (robot frame) on every ray from UNSEEN_GAP_M beyond the body to reach."""
    g = UNSEEN_GAP_M
    grown = replace(footprint, front=footprint.front + g, rear=footprint.rear + g,
                    half_width=footprint.half_width + g)  # fmt: skip
    steps = np.arange(0.0, reach + UNSEEN_STEP_M, UNSEEN_STEP_M)
    radii = body_edge(grown, rays)[:, None] + steps[None, :]
    a = np.broadcast_to(rays[:, None], radii.shape)
    return np.column_stack(((radii * np.cos(a)).ravel(), (radii * np.sin(a)).ravel()))


def arc_poses(cmd, u: np.ndarray) -> np.ndarray:
    """Return (K, 3) poses (x, y, yaw) reached with the constant twist cmd after each u (s)."""
    u = np.asarray(u, dtype=float)
    theta = cmd.wz * u
    if abs(cmd.wz) <= ARC_EPS:
        return np.column_stack((cmd.vx * u, cmd.vy * u, theta))
    sin, one_minus_cos = np.sin(theta), 1.0 - np.cos(theta)
    x = (cmd.vx * sin - cmd.vy * one_minus_cos) / cmd.wz
    y = (cmd.vx * one_minus_cos + cmd.vy * sin) / cmd.wz
    return np.column_stack((x, y, theta))


def brakes_into(
    footprint: Footprint, limits: Limits, cmd, points: np.ndarray, turn_margin: float
) -> bool:
    """Return True when braking from cmd (vx, vy, wz) on its arc takes the body into points."""
    # the side that leads the translation may not enter one at all; elsewhere a turn may swing
    # the body into one by turn_margin (m). Braking keeps the curvature: the slower of the two
    # stops sets the extent of the arc.
    v, w = math.hypot(cmd.vx, cmd.vy), abs(cmd.wz)
    if v <= EPS and w <= EPS:
        return False
    horizon = limits.reaction_time + 0.5 * max(v / limits.max_decel, w / limits.max_yaw_accel)
    poses = arc_poses(cmd, np.linspace(horizon / ARC_STEPS, horizon, ARC_STEPS))
    heading = np.array([cmd.vx, cmd.vy]) if v > EPS else np.zeros(2)
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    dx, dy = points[None, :, 0] - poses[:, 0, None], points[None, :, 1] - poses[:, 1, None]
    near = dx * dx + dy * dy <= footprint.reach_radius**2 + 1e-9  # (poses, points)
    if not near.any():
        return 0.0 < v * horizon < LEAD_M and _creeps_in(footprint, cmd, v, points)
    keep = near.any(axis=0)
    dx, dy = dx[:, keep], dy[:, keep]
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    local = np.stack((c * dx + s * dy, -s * dx + c * dy), axis=-1).reshape(-1, 2)  # all poses
    touched = local[body_contains(footprint, local)]  # the shrunk body's points are among them
    if np.any(touched @ heading > 1e-9) or np.any(body_contains(footprint, touched, -turn_margin)):
        return True
    # the unseen points start UNSEEN_GAP_M beyond the body: a command braking within it would
    # creep into them without end, so its translation is also checked straight over LEAD_M
    return 0.0 < v * horizon < LEAD_M and _creeps_in(footprint, cmd, v, points)


def _creeps_in(footprint: Footprint, cmd, v: float, points: np.ndarray) -> bool:
    """Return True when the translation of cmd reaches a point within LEAD_M straight on."""
    return swept_clearance(footprint, cmd.vx / v, cmd.vy / v, points) <= LEAD_M
