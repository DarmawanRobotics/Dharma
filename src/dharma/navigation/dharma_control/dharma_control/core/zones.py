"""The protective field as an operator sees it: its zones now and the points that limit it."""

# The field is speed and separation monitoring, not fixed zones: what it does depends on the
# command. For the newest command this draws its translation part: the footprint swept along
# the commanded direction up to the distance where an obstacle stops the robot (stop zone) and
# up to where it slows the commanded speed (limited zone). Standing still (or only turning) the
# zones grow all around the footprint, the room a start in any direction needs. Turns are
# checked by the field too: while it turns, the points in the ring the body sweeps are limited.
# With field.static_enabled and a fresh perception/safety_moving, 'static' flags every point (true:
# static): a static point's level is that of the static zones (static sizes, no person allowance).

from __future__ import annotations

import math

import numpy as np

from dharma_control.core.command import Command
from dharma_control.core.field import FieldState, ProtectiveField
from dharma_control.core.scan import ScanView
from dharma_control.core.static import static_size
from dharma_utils.safety import box_distance, entry_distances, protective_distance

EPS = 1e-6
SEEN, LIMITED, STOP = 0, 1, 2  # the level of a point
ARC_STEPS = 4  # segments of each rounded corner of a zone around a standing robot
DIGITS = 2  # cm in the JSON


def distances(field: ProtectiveField, speed: float, remote: bool, static=False) -> tuple:
    """Return (stop, limited) distances (m) beyond the footprint for a speed (m/s)."""
    config, lim = field.config, field.limits
    margin = config.remote_margin if remote else config.margin
    creep = field.creep_speed(remote)
    human = config.human_speed
    if static:  # a static obstacle: its own gap, no person allowance
        margin, human = static_size(config.static_margin, margin), 0.0

    def reach(v: float) -> float:  # the room below which the field allows less than v
        return margin + protective_distance(v, lim.max_decel, lim.reaction_time, human, creep)

    stop = reach(config.min_speed)
    return stop, max(stop, reach(speed))


def hull(points: np.ndarray) -> np.ndarray:
    """Return the convex hull of a few points, counter-clockwise (monotone chain)."""
    pts = sorted({(round(float(x), 6), round(float(y), 6)) for x, y in points})
    if len(pts) < 3:
        return np.asarray(pts, dtype=float).reshape(-1, 2)

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2:
                (ax, ay), (bx, by) = out[-2], out[-1]
                if (bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax) > 0.0:
                    break
                out.pop()
            out.append(p)
        return out[:-1]

    return np.asarray(half(pts) + half(pts[::-1]), dtype=float)


def swept_zone(field: ProtectiveField, ux: float, uy: float, reach: float) -> np.ndarray:
    """Return the footprint (widened across the motion) swept reach (m) along (ux, uy)."""
    fp, lateral = field.footprint, field.config.lateral_margin
    grow_x, grow_y = lateral * abs(uy), lateral * abs(ux)  # as entry_distances widens it
    f, r, w = fp.front + grow_x, fp.rear + grow_x, fp.half_width + grow_y
    corners = np.array([[f, w], [-r, w], [-r, -w], [f, -w]])
    return hull(np.vstack((corners, corners + reach * np.array([ux, uy]))))


def ring_zone(field: ProtectiveField, reach: float) -> np.ndarray:
    """Return the footprint grown by reach (m) all around, rounded corners, counter-clockwise."""
    fp = field.footprint
    out = []
    for (cx, cy), start in zip(fp.corners(), (0.0, 0.5, 1.0, 1.5)):
        a = (start + np.linspace(0.0, 0.5, ARC_STEPS + 1)) * math.pi
        out.append(np.column_stack((cx + reach * np.cos(a), cy + reach * np.sin(a))))
    return np.vstack(out)


def levels(
    field: ProtectiveField, cmd: Command, points: np.ndarray, reach: tuple, lateral=None
) -> np.ndarray:
    """Return SEEN, LIMITED or STOP for every point (robot frame) against the zones of cmd."""
    stop, limited = reach
    lateral = field.config.lateral_margin if lateral is None else lateral
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    out = np.full(len(p), SEEN, dtype=np.int64)
    if not len(p):
        return out
    speed = cmd.speed
    if speed > EPS:
        free = entry_distances(field.footprint, cmd.vx / speed, cmd.vy / speed, p, lateral)
        free[box_distance(field.footprint, p) <= 0.0] = 0.0
    else:
        free = box_distance(field.footprint, p)
    out[free < limited] = LIMITED
    out[free < stop] = STOP
    if abs(cmd.wz) > EPS:  # turning: what the body sweeps limits the turn
        r = np.hypot(p[:, 0], p[:, 1])
        out[(out == SEEN) & (r <= field.footprint.circumscribed_radius)] = LIMITED
    return out


def rounded(values) -> list:
    """Return numbers rounded to cm (finite ones only are passed)."""
    return [round(float(v), DIGITS) for v in values]


def field_view(
    field: ProtectiveField, cmd: Command, view: ScanView, remote: bool, state: FieldState
) -> dict:
    """Return control/field_view: the zones of cmd, the scan's points and the blind sectors."""
    speed = cmd.speed if math.isfinite(cmd.speed) else 0.0
    reach = distances(field, speed, remote)
    out = {'t': 'field', 'state': state.value, 'speed': round(speed, 2), 'heading': None}
    out.update(stop=round(reach[0], 2), limited=round(reach[1], 2))
    if speed > EPS:
        ux, uy = cmd.vx / speed, cmd.vy / speed
        out['heading'] = round(math.atan2(uy, ux), 3)
        zones = [swept_zone(field, ux, uy, d) for d in reach]
    else:
        zones = [ring_zone(field, d) for d in reach]
    points = np.asarray(view.points, dtype=float).reshape(-1, 2)
    static = view.static
    shown = field.config.static_enabled and static is not None and len(static) == len(points)
    finite = np.isfinite(points).all(axis=1)
    points = points[finite]
    static = np.asarray(static, dtype=bool)[finite] if shown else np.zeros(len(points), bool)
    off = state in (FieldState.OFF, FieldState.STALE)  # nothing is held by the field
    marks = np.zeros(len(points), dtype=np.int64)
    if not off:
        marks[~static] = levels(field, cmd, points[~static], reach)
        if static.any():
            near = distances(field, speed, remote, static=True)
            lateral = field.static_arc.lateral_margin
            marks[static] = levels(field, cmd, points[static], near, lateral)
    out['stop_zone'] = [] if off else [rounded(p) for p in zones[0]]
    out['limited_zone'] = [] if off else [rounded(p) for p in zones[1]]
    out['points'] = [[*rounded(p), int(m)] for p, m in zip(points, marks)]
    if shown:  # parallel to points (true: a static obstacle), only with a fresh safety_moving
        out['static'] = [bool(s) for s in static]
    out['blind'] = rounded(view.blocked_angles)
    out['sector'] = round(float(view.sector_width), 4)
    out['settings'] = field.settings()
    return out
