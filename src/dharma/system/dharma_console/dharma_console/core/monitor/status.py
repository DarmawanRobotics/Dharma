"""Readable lines of the Dharma status messages."""

from __future__ import annotations

from typing import Any

from dharma_console.core.monitor.text import Line, degrees, enum_label, fmt

GOOD = {'OK', 'LOCALIZED', 'FOLLOWING', 'APPROACHING', 'DWELLING', 'GOAL_REACHED', 'ARRIVED'}
BAD = {'ERROR', 'LOST', 'FAILED', 'BLOCKED', 'STALE', 'BLIND'}
IDLE = {'INACTIVE', 'IDLE'}
BATTERY_STATUS = {1: 'charging', 2: 'discharging', 3: 'not charging', 4: 'full'}


def level_of(label: str) -> str:
    """Return the severity of a state name."""
    if label in BAD:
        return 'error'
    if label in GOOD or label in IDLE:
        return 'ok' if label in GOOD else 'info'
    return 'warn'


def state_line(msg: Any, field: str = 'state', title: str = '') -> Line:
    """Return 'title: NAME' coloured by the state."""
    label = enum_label(msg, field, getattr(msg, field))
    return Line(f'{title}: {label}' if title else label, level_of(label))


def message_line(msg: Any) -> list[Line]:
    """Return the status message text, when there is one."""
    text = str(getattr(msg, 'message', '') or '')
    return [Line(text, 'dim')] if text else []


def control(msg: Any) -> list[Line]:
    """Return mode (with who drives), e-stop, arming and the protective field."""
    mode = enum_label(msg, 'mode', msg.mode)
    driver = msg.remote_source if mode == 'REMOTE' else msg.docking_source
    source = f' ({driver})' if driver else ''
    lines = [Line(f'Mode: {mode}{source}', 'info')]
    if msg.estop:
        reasons = ', '.join(msg.estop_reasons) or 'no reason given'
        lines.append(Line(f'E-STOP engaged: {reasons}', 'error'))
    else:
        lines.append(Line('E-stop: released', 'ok'))
    if not msg.armed:
        lines.append(Line('Not armed: waiting for a neutral command', 'warn'))
    field = enum_label(msg, 'field', msg.field)
    text = f'Field: {field}, clearance {fmt(msg.clearance)} m, speed x{fmt(msg.speed_scale)}'
    lines.append(Line(text, level_of(field) if field != 'LIMITED' else 'warn'))
    return lines


def navigation(msg: Any) -> list[Line]:
    """Return the route state, progress and pause reasons."""
    lines = [state_line(msg, title='Route')]
    if msg.count:
        text = f'waypoint {msg.index}/{msg.count}, {fmt(msg.remaining, 1)} m to go, '
        lines.append(Line(text + f'cross-track {fmt(msg.cross_track)} m'))
    if msg.pause_reasons:
        lines.append(Line('paused: ' + ', '.join(msg.pause_reasons), 'warn'))
    return lines + message_line(msg)


def planner(msg: Any) -> list[Line]:
    """Return the goal being planned, nothing while idle."""
    label = enum_label(msg, 'state', msg.state)
    if label == 'IDLE':
        return []
    goal = f'goal ({fmt(msg.goal_x, 1)}, {fmt(msg.goal_y, 1)}), {fmt(msg.remaining, 1)} m to go'
    return [state_line(msg, title='Planner'), Line(goal), *message_line(msg)]


def docking(msg: Any) -> list[Line]:
    """Return the docking state and the dock tag or the charging point, nothing while idle."""
    label = enum_label(msg, 'state', msg.state)
    if label == 'IDLE':
        return []
    if getattr(msg, 'mode', '') == 'charging_point':
        word = msg.charge_state or 'unknown'
        detail = f'charging point {fmt(msg.remaining)} m, yaw error {degrees(msg.yaw_error)} deg'
        detail += f', charge_state {word}'
    else:
        tag = 'tag visible' if msg.tag_visible else f'tag seen {fmt(msg.tag_age, 1)} s ago'
        detail = f'{tag}, {fmt(msg.remaining)} m, lateral {fmt(msg.lateral)} m'
    return [state_line(msg, title='Docking'), Line(detail), *message_line(msg)]


def localization(msg: Any) -> list[Line]:
    """Return the localization state, uncertainty and last correction."""
    source = f' ({msg.source})' if msg.source else ''
    first = state_line(msg, title='Localization')
    detail = f'sigma {fmt(msg.sigma_xy)} m / {degrees(msg.sigma_yaw)} deg, '
    detail += f'corrected {fmt(msg.since_correction, 0)} s ago'
    return [Line(first.text + source, first.level), Line(detail), *message_line(msg)]


def odometry(msg: Any) -> list[Line]:
    """Return the odometry state, speed and tilt."""
    detail = f'speed {fmt(msg.speed)} m/s, tilt {degrees(msg.tilt)} deg'
    return [state_line(msg, title='Odometry'), Line(detail), *message_line(msg)]


def trip(msg: Any) -> list[Line]:
    """Return the distance and speeds since the last trip reset."""
    hours = msg.moving_sec / 3600.0
    text = f'Trip {fmt(msg.distance / 1000.0)} km in {fmt(hours, 1)} h, '
    return [Line(text + f'avg {fmt(msg.average)} m/s, top {fmt(msg.max_speed)} m/s', 'dim')]


def site(msg: Any) -> list[Line]:
    """Return the loaded site and what it holds."""
    if not msg.site:
        return [Line('Site: none loaded', 'warn')]
    holds = f'map {"yes" if msg.has_map else "no"}, {msg.tags} tags, {msg.routes} routes'
    mapping = ', mapping' if msg.mapping else ''
    return [Line(f'Site: {msg.site}', 'ok'), Line(holds + mapping), *message_line(msg)]


def health(msg: Any) -> list[Line]:
    """Return the health level, its speed limit and every issue."""
    label = enum_label(msg, 'level', msg.level)
    level = {'OK': 'ok', 'WARN': 'warn'}.get(label, 'error')
    lines = [Line(f'Health: {label}, speed x{fmt(msg.speed_scale)}', level)]
    return lines + [Line(f'- {issue}', level) for issue in msg.issues]


def battery(msg: Any) -> list[Line]:
    """Return charge, voltage and charging state of a BatteryState."""
    percent = msg.percentage * 100.0 if msg.percentage <= 1.0 else msg.percentage
    status = BATTERY_STATUS.get(int(msg.power_supply_status), '')
    level = 'error' if percent < 10.0 else 'warn' if percent < 25.0 else 'ok'
    status = f', {status}' if status else ''
    return [Line(f'Battery: {fmt(percent, 0)} %, {fmt(msg.voltage, 1)} V{status}', level)]
