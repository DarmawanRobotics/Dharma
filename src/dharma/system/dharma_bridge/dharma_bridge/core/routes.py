"""Routes of the active site on disk (<sites_dir>/<site>/routes/*.csv), as the app lists them."""

from __future__ import annotations

import os

from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.streams import route_rows
from dharma_bridge.core.types import MAX_JSON
from dharma_utils.io import RouteError, read_route, valid_name

__all__ = [
    'RouteError',
    'RouteTooLargeError',
    'file_refusal',
    'list_routes',
    'route_info',
    'route_rows',
    'site_path',
]

ANSWER_ROOM = MAX_JSON - 512  # the data of one answer; the rest is its id and message
INFO_POINTS = 400  # the most points route_info sends; halved until the answer fits


class RouteTooLargeError(RouteError):
    """A route that does not fit in one answer, even thinned to its stop points."""


def file_refusal(file) -> str | None:
    """Return why file is not a route of the site, or None: a name only, never a path."""
    stem = file[:-4] if isinstance(file, str) and file.endswith('.csv') else ''
    if not valid_name(stem):
        return 'file must be a route name like 20261015_093012.csv'
    return None


def site_path(site: str, file: str) -> str:
    """Return the route path relative to sites_dir (what navigation/load_path takes)."""
    return f'{site}/routes/{file}'


def fits(value) -> bool:
    """Return True when value fits in the data of one answer."""
    return len(encode_json({'data': value})) <= ANSWER_ROOM


def list_routes(directory: str) -> list[dict]:
    """Return {file, created} of the routes in directory, newest first, as many as fit."""
    try:
        names = [n for n in os.listdir(directory) if file_refusal(n) is None]
    except OSError:
        return []
    entries = []
    for name in names:
        try:
            created = os.path.getmtime(os.path.join(directory, name))
        except OSError:
            continue
        entries.append({'file': name, 'created': round(created, 3)})
    entries.sort(key=lambda e: (-e['created'], e['file']))
    while entries and not fits(entries):
        entries = entries[: len(entries) * 3 // 4]
    return entries


def route_info(directory: str, file: str) -> dict:
    """Return {file, points, created} of one route; raise RouteError when it cannot be sent."""
    full = os.path.join(directory, file)
    points = [(p.x, p.y, p.dwell_sec) for p in read_route(full)]
    try:
        created = round(os.path.getmtime(full), 3)
    except OSError as error:
        raise RouteError(f'{file}: {error}') from error
    keep = INFO_POINTS
    info = {'file': file, 'points': route_rows(points, keep), 'created': created}
    while keep > 2 and not fits(info):
        keep //= 2
        info['points'] = route_rows(points, keep)
    if not fits(info):
        raise RouteTooLargeError(f'{file}: too large for one answer')
    return info
