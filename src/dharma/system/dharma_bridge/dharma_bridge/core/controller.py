"""The follower's path controllers: navigation/controller in words, the switch and the plan."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import struct

ROUTE_RUNNING = frozenset(
    {'JOINING', 'FOLLOWING', 'APPROACHING', 'DWELLING', 'PAUSED', 'BLOCKED'}
)  # navigation states of a route in progress: the controller is not switched under it
MAX_PLAN_POINTS = 200  # more poses than any horizon: the rest are left out
MAX_STATUS_KEYS = 16  # a controller status larger than this is not reported
SHIFT_FIGURES = ('offset', 'target', 'limit')  # m, +left: path shift's offsets and its limit


@dataclass(frozen=True)
class ControllerView:
    """navigation/controller: the controllers offered, the active one and its status."""

    controllers: tuple = ()
    controller: str = ''
    status: dict | None = None  # the active controller's own small status; None: it has none
    path_shift: dict | None = None  # {active, offset, target, limit}; None: not reported


def controller_view(text: str) -> ControllerView | None:
    """Return the follower's controller JSON in words, or None when it is not that JSON."""
    try:
        body = json.loads(text)
    except ValueError:
        return None
    if not isinstance(body, dict):
        return None
    names, name, status = body.get('controllers'), body.get('controller'), body.get('status')
    if not isinstance(names, list) or not all(isinstance(n, str) for n in names):
        return None
    if not isinstance(name, str):
        return None
    if not isinstance(status, dict) or len(status) > MAX_STATUS_KEYS:
        status = None
    else:
        status = {str(k): plain(v) for k, v in status.items()}
    return ControllerView(tuple(names), name, status, shift_view(body.get('path_shift')))


def shift_view(value) -> dict | None:
    """Return the follower's path shift report in plain values, or None when it is not one."""
    if not isinstance(value, dict) or not isinstance(value.get('active'), bool):
        return None
    out = {'active': value['active']}
    for key in SHIFT_FIGURES:  # a finite number (m), else None
        figure = value.get(key)
        number = isinstance(figure, (int, float)) and not isinstance(figure, bool)
        out[key] = plain(figure) if number else None
    return out


def plain(value):
    """Return a status value the state can carry: bool, finite number, short text, or None."""
    if isinstance(value, bool) or value is None:
        return value
    if isinstance(value, (int, float)):
        return round(float(value), 3) if math.isfinite(value) else None
    if isinstance(value, str):
        return value[:64]
    return None


def controller_fields(view: ControllerView | None) -> dict:
    """Return controllers, controller, the status under the controller's name, path_shift."""
    if view is None:
        return {'controllers': [], 'controller': ''}
    fields = {'controllers': list(view.controllers), 'controller': view.controller}
    reserved = ('controllers', 'controller', 'path_shift')  # no controller status goes there
    if view.status is not None and view.controller not in reserved:
        fields[view.controller] = dict(view.status)
    if view.path_shift is not None:
        fields['path_shift'] = dict(view.path_shift)
    return fields


def controller_refusal(name, view: ControllerView | None, nav_state: str | None) -> str | None:
    """Return why set_controller {name} is refused, or None."""
    if not isinstance(name, str) or not name:
        return 'set_controller needs args.name'
    if view is None:
        return 'the path follower is not running'
    if name not in view.controllers:
        offered = ', '.join(view.controllers) or 'none'
        return f'controller {name} is unknown or not installed on this robot (offered: {offered})'
    if nav_state in ROUTE_RUNNING:
        return 'a route is running: stop it first'
    return None


def plan_payload(points) -> bytes:
    """Return the M_NP_NA_1 payload: float32 little-endian x, y pairs (map frame)."""
    pairs = [(x, y) for x, y in points if math.isfinite(x) and math.isfinite(y)]
    pairs = pairs[:MAX_PLAN_POINTS]
    return struct.pack(f'<{2 * len(pairs)}f', *(v for pair in pairs for v in pair))
