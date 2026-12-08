"""Routes of the active site on disk (<sites_dir>/<site>/routes/*.csv): listed, read, deleted."""

from __future__ import annotations

import os

from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.streams import route_rows
from dharma_bridge.core.types import MAX_JSON
from dharma_utils.io import RouteError, expand, fsync_dir, read_route, valid_name

__all__ = [
    'DELETED',
    'LoadCalls',
    'RouteError',
    'RouteTooLargeError',
    'delete_route',
    'file_refusal',
    'list_routes',
    'recorded_file',
    'remembered_route',
    'route_info',
    'route_rows',
    'site_path',
]

ANSWER_ROOM = MAX_JSON - 512  # the data of one answer; the rest is its id and message
INFO_POINTS = 400  # the most points route_info sends; halved until the answer fits
DELETED = '.deleted'  # <routes>/.deleted: where delete_route moves a route, to restore by hand
SUFFIXES = 1000  # names tried in .deleted: <file>, then <stem>-1.csv, ... (as the recorder does)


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


def deleted_name(trash: str, file: str) -> str:
    """Return a name for file that trash does not hold yet: file, else <stem>-<n>.csv."""
    stem = file[:-4]
    for n in range(SUFFIXES):
        name = file if n == 0 else f'{stem}-{n}.csv'
        if not os.path.lexists(os.path.join(trash, name)):
            return name
    raise OSError(f'{trash}: no free name for {file}')


def delete_route(directory: str, file: str) -> str:
    """Move a route into directory/.deleted by one rename, never a copy; return its name there."""
    refusal = file_refusal(file)
    if refusal is not None:
        raise ValueError(refusal)
    source = os.path.join(directory, file)
    if not os.path.isfile(source):
        raise FileNotFoundError(f'{source}: no such route')
    trash = os.path.join(directory, DELETED)
    os.makedirs(trash, exist_ok=True)
    name = deleted_name(trash, file)  # the bridge is the only writer of .deleted
    os.rename(source, os.path.join(trash, name))
    fsync_dir(trash)
    fsync_dir(directory)
    return name


def recorded_file(message) -> str | None:
    """Return the route file that a route/start answer names ('recording <path>'), or None."""
    word, _, path = message.partition(' ') if isinstance(message, str) else ('', '', '')
    name = os.path.basename(path.strip())
    return name if word == 'recording' and file_refusal(name) is None else None


def remembered_route(path: str) -> str | None:
    """Return the real path of the route the path loader remembers in path, or None."""
    if not path:
        return None
    try:
        with open(expand(path), encoding='utf-8') as f:
            text = f.read().strip()
        if not text or '\x00' in text:  # Python 3.8 (Foxy) realpath takes a NUL without raising
            return None
        return os.path.realpath(expand(text))
    except (OSError, ValueError):  # no file yet, unreadable, not text or a NUL: no route known
        return None


class LoadCalls:
    """The bridge's load_route calls that the path loader may still be working on."""

    def __init__(self):
        self._count = 0
        self._running: dict[int, str] = {}  # call number -> real path of its route, until it ends
        self._unanswered: dict[int, str] = {}  # the same, of the calls that ended unanswered

    def begin(self, path: str) -> int:
        """Note a call that loads the route at path; return its number for end() or forget()."""
        self._count += 1
        self._running[self._count] = path
        return self._count

    def forget(self, call: int):
        """Drop a call that never went out: no path loader got it."""
        self._running.pop(call, None)

    def end(self, call: int, ok: bool, answered: bool):
        """Note the end of a call; one that loaded its route ends the unanswered ones before it."""
        path = self._running.pop(call, None)
        if path is not None and not answered:  # the path loader may still load and remember it
            self._unanswered[call] = path
        elif ok:  # the path loader answers in turn: it is past every call sent before this one
            self._unanswered = {n: p for n, p in self._unanswered.items() if n > call}

    def abandon(self):
        """End every running call unanswered: the session that awaited the answers has ended."""
        self._unanswered.update(self._running)
        self._running.clear()

    def refusal(self, path: str, file: str) -> str | None:
        """Return why the route at path (file) may not be deleted while it may load, or None."""
        if path in self._running.values():
            return f'{file} is being loaded: wait for load_route'
        if path in self._unanswered.values():
            return f'{file} may still be loading: load another route first'
        return None
