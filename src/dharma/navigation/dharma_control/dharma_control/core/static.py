"""Static obstacles in the protective field (field.static_*, perception/safety_moving)."""

# A moving obstacle keeps every rule of the field (the person allowance of human_speed, margin,
# lateral_margin, min_gap). A static one, which perception knows to be static, is passed closer:
# no person allowance (its separation is the robot's own stop) and the static_* sizes, in the
# translation and along the arc of a curved command. A turn in place keeps its room for both:
# drift, front gap and yaw_margin are the body's own motion and the self-filter band, no person.
# A person standing still counts as static until they move, so while a static obstacle is within
# static_slow_distance of the body (or a part) the translation is capped at static_slow_speed.

from __future__ import annotations

import math

import numpy as np

from dharma_control.core.arc import ArcCheck, settled
from dharma_control.core.command import Command
from dharma_control.core.config import FieldConfig
from dharma_control.core.scan import NO_POINTS, ScanView
from dharma_utils.robot import Footprint
from dharma_utils.safety import box_distance

SIZES = ('static_margin', 'static_lateral_margin')  # floored by static_min_gap


def static_size(size: float, moving: float) -> float:
    """Return a static size: at most the moving one (negative: the moving one)."""
    return moving if size < 0.0 else min(size, moving)


def split(view: ScanView, config: FieldConfig) -> tuple:
    """Return (moving, static) points of the view: all moving without a usable split."""
    mask = view.static
    if not config.static_enabled or mask is None or len(mask) != len(view.points):
        return view.points, NO_POINTS
    return view.points[~mask], view.points[mask]


def floors(config: FieldConfig) -> dict:
    """Return the floors of the static sizes set (static_min_gap, negative: min_gap)."""
    gap = static_size(config.static_min_gap, config.min_gap)
    if gap <= 0.0:
        return {}
    return {n: gap for n in SIZES if getattr(config, n) >= 0.0}  # negative: the moving size


def static_distance(footprint: Footprint, static: np.ndarray) -> float:
    """Return the distance (m) of the nearest static point from the body and its parts."""
    if not len(static):
        return math.inf
    near = float(box_distance(footprint, static).min())
    for centre, box in footprint.boxes():
        near = min(near, float(box_distance(box, static - centre).min()))
    return near


def slowed(cmd: Command, static: np.ndarray, footprint: Footprint, config: FieldConfig):
    """Return cmd with its translation capped near a static obstacle (static_slow_*)."""
    cap, speed = config.static_slow_speed, cmd.speed
    if not len(static) or config.static_slow_distance <= 0.0 or speed <= cap:
        return cmd
    if static_distance(footprint, static) > config.static_slow_distance:
        return cmd
    return cmd.scaled(cap / speed)  # the curve kept: its turn scaled alike


def arc_scale(arcs: tuple, cmd: Command, points, gap: float, static, static_gap, yaw) -> float:
    """Return the scale of a curved command: moving points (gap) and static ones (static_gap)."""
    arc, static_arc = arcs  # ArcCheck of lateral_margin and of the static one
    scale = arc.scale(cmd, points, gap, yaw)
    if not len(static) or scale <= 0.0:
        return scale
    scale = min(scale, static_arc.scale(cmd, static, static_gap, yaw))
    if not arc.straight or not 0.0 < scale < 1.0:
        return scale

    # straight on, a slower curve stops at another heading: both kinds must fit the scaled one
    def fits(scaled: Command) -> bool:
        clear: ArcCheck = static_arc
        return clear.fits(scaled, static, static_gap, yaw) and arc.fits(scaled, points, gap, yaw)

    return settled(fits, cmd, scale)
