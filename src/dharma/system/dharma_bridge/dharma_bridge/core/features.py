"""features: the robot's optional safety behaviours the app switches and tunes (no ROS here)."""

# make_room and retreat are live parameters of the path follower (<feature>.<key>), the side
# camera is the side_camera node's live `enabled`. A feature whose node or parameters are missing
# is not available. The values are kept in the robot's tuning file, like field_size.

from __future__ import annotations

import math

from dharma_bridge.core.controller import ROUTE_RUNNING

FEATURES = 'features'
RESET = 'reset'  # {"reset": true}: the tuning file forgets them (the profile's after restart)
MAKE_ROOM, RETREAT, SIDE_CAMERA = 'make_room', 'retreat', 'side_camera'
ENABLED, MODE, SHADOW = 'enabled', 'mode', 'shadow'
BOOL = 'bool'
# what the app may set: a switch, or (min, max, unit); the follower's own ranges are wider
KEYS = {
    MAKE_ROOM: {
        ENABLED: BOOL,
        'pre_turn_distance': (0.0, 0.30, 'm'),
        'max_distance': (0.20, 1.00, 'm'),
    },
    RETREAT: {
        ENABLED: BOOL,
        'distance': (0.10, 0.50, 'm'),
        'max_angle_deg': (0.0, 75.0, 'deg'),
        'after_sec': (0.5, 5.0, 's'),  # still this long in an emergency first
    },
    SIDE_CAMERA: {ENABLED: BOOL},  # and the read-only mode: shadow
}
ORDER = (MAKE_ROOM, RETREAT, SIDE_CAMERA)
FOLLOWER = (MAKE_ROOM, RETREAT)  # parameters of the path follower
DRIVING = 'not while the robot drives: stop first'
BRAKING = 'side camera braking is not validated'
RESET_ALONE = 'features reset is {"reset": true} alone'


def parameter_name(feature: str, key: str) -> str:
    """Return the node's parameter of a feature's key: <feature>.<key>, the side camera's key."""
    return key if feature == SIDE_CAMERA else f'{feature}.{key}'


def features_refusal(args: dict) -> str | None:
    """Return why features args are refused, or None ({} reads them)."""
    if RESET in args:
        return None if args == {RESET: True} else RESET_ALONE
    unknown = sorted(set(args) - set(ORDER))
    if unknown:
        return f'features knows {", ".join(ORDER)}, not {", ".join(unknown)}'
    for feature in ORDER:
        if feature in args:
            refusal = key_refusal(feature, args[feature])
            if refusal is not None:
                return refusal
    return None


def key_refusal(feature: str, values) -> str | None:
    """Return why the keys of one feature are refused, or None."""
    if not isinstance(values, dict):
        return f'{feature} takes an object of its keys'
    keys = (*KEYS[feature], MODE) if feature == SIDE_CAMERA else tuple(KEYS[feature])
    unknown = sorted(set(values) - set(keys))
    if unknown:
        return f'{feature} knows {", ".join(keys)}, not {", ".join(unknown)}'
    for key, value in values.items():
        refusal = value_refusal(feature, key, value)
        if refusal is not None:
            return refusal
    return None


def value_refusal(feature: str, key: str, value) -> str | None:
    """Return why one key's value is refused, or None."""
    name = f'{feature}.{key}'
    if key == MODE:
        if value == SHADOW:
            return None
        return BRAKING if value == 'brake' else f"{name} is '{SHADOW}' only"
    kind = KEYS[feature][key]
    if kind == BOOL:
        return None if isinstance(value, bool) else f'{name} must be true or false'
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return f'{name} must be a number'
    if not math.isfinite(value) or not kind[0] <= value <= kind[1]:
        return f'{name} must be {kind[0]:g}..{kind[1]:g} {kind[2]}'
    return None


def wanted(args: dict) -> dict:
    """Return the changes of valid args, {feature: {key: value}}: no mode, no empty feature."""
    out = {}
    for feature in ORDER:
        values = {k: v for k, v in dict(args.get(feature) or {}).items() if k != MODE}
        if values:
            out[feature] = values
    return out


def driving_refusal(change: dict, nav_state: str | None) -> str | None:
    """Return DRIVING for a make_room or retreat change while a route (or its manoeuvre) runs."""
    if nav_state in ROUTE_RUNNING and any(f in change for f in FOLLOWER):
        return DRIVING
    return None


def feature_values(feature: str, values) -> dict | None:
    """Return a feature's keys from its parameters (bool, float or None each), None if missing."""
    keys = KEYS[feature]
    if values is None or len(values) != len(keys):
        return None
    out = {}
    for (key, kind), value in zip(keys.items(), values):
        if kind == BOOL:
            if not isinstance(value, bool):
                return None
            out[key] = value
        elif isinstance(value, bool) or not isinstance(value, float) or not math.isfinite(value):
            return None
        else:
            out[key] = round(value, 3)
    if feature == SIDE_CAMERA:
        out[MODE] = SHADOW
    return out


def unavailable_refusal(change: dict, found: dict) -> str | None:
    """Return why a change names a feature this robot does not have, or None."""
    for feature in ORDER:
        if feature in change and found.get(feature) is None:
            return f'{feature} is not available on this robot'
    return None


def applied(found: dict, change: dict, features) -> dict:
    """Return found with the change of the given features applied (they were set)."""
    out = dict(found)
    for feature in features:
        out[feature] = {**out[feature], **change[feature]}
    return out


def answer_data(found: dict) -> dict:
    """Return the answer's data: every feature, {"available": false} for a missing one."""
    data = {}
    for feature in ORDER:
        values = found.get(feature)
        data[feature] = {'available': False} if values is None else {'available': True, **values}
    return data


def kept_values(feature: str, values: dict) -> dict:
    """Return the tuning file's entries of a feature in use: parameter name -> value."""
    return {parameter_name(feature, k): values[k] for k in KEYS[feature]}


def forgotten(features) -> dict:
    """Return the tuning file's entries of the features removed: parameter name -> None."""
    return {parameter_name(f, k): None for f in features for k in KEYS[f]}


def tuned(data: dict, section: str, values: dict) -> dict:
    """Return data with section's parameters set (value None: removed), the rest kept."""
    # a dotted name is kept nested under its group (one spelling only), like field_size
    out = dict(data)
    node = dict(out.get(section) or {})
    params = dict(node.get('ros__parameters') or {})
    for name, value in values.items():
        params.pop(name, None)
        group, _, key = name.rpartition('.')
        if not group:
            if value is not None:
                params[name] = value
            continue
        nested = params.pop(group, None)
        nested = dict(nested) if isinstance(nested, dict) else {}
        nested.pop(key, None)
        if value is not None:
            nested[key] = value
        if nested:
            params[group] = nested
    if params:
        out[section] = {**node, 'ros__parameters': params}
    else:
        out.pop(section, None)
    return out
