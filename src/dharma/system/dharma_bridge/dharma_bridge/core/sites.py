"""Sites of the handheld: names, refusals, the busy rule, the site list and the route guard."""

from __future__ import annotations

from dataclasses import dataclass
import os
import re

from dharma_bridge.core.charge import charge_refusal
from dharma_bridge.core.elements import encode_json
from dharma_bridge.core.routes import ANSWER_ROOM, file_refusal
from dharma_utils.io import SiteLayout, expand, list_sites, valid_name

SITE_COMMANDS = (
    'list_sites',
    'load_site',
    'mapping_start',
    'mapping_save',
    'mapping_stop',
    'rename_site',
    'delete_site',
)
# navigation states of a route that runs (OFF_PATH, GOAL_REACHED, FAILED, INACTIVE do not)
ROUTE_RUNNING = frozenset(('JOINING', 'FOLLOWING', 'APPROACHING', 'DWELLING', 'PAUSED', 'BLOCKED'))
# docking/status words (core/docking.py) of a docking under way or on the dock; idle, failed not
DOCKING_STATES = frozenset(('going', 'aligning', 'program', 'docked', 'undocking'))
TRASH = '.deleted'  # <sites_dir>/.deleted: where delete_site moves a site, restored by hand
SUFFIXES = 1000  # names tried in the trash: <site>, then <site>-1 ... <site>-999
DOCK_FILE = 'charging_point.json'  # a site's charging point (mark_dock)

NAME_RULE = '{} must be a site name: a-z 0-9 _ -, 1-48, starting with a-z or 0-9'
FLAG_RULE = '{} must be true or false'
NO_STATUS = 'no site status: the site manager does not run'
MISSING = 'no site {}'
ACTIVE = '{} is the active site: load another site first'
NOT_ACTIVE = '{} is not the active site: load it first'
REMAP = '{} is not the active site: load it first, or map it again from the start'
SAME_NAME = '{} already has that name'
EXISTS = '{} already exists'
NOT_MAPPING = 'not mapping: start mapping first'
OTHER_ROUTE = 'the loaded route is not of {}: load one of its routes first'
ROUTE = 'a route is running: stop it first'
RECORDING = 'a route is being recorded: stop the recording first'
DOCKING = 'the robot is docking: wait for it or stop docking first'
MAPPING = 'mapping {}: stop mapping first'
CHANGING = 'a site change is running: wait for it'
TAGS = 'tags are being recorded: wait for the recording'
PATROL = 'a dock patrol is running: nav_stop ends it'

# a path token: / or ~/ not after a letter, digit, _ or . (so mapping/stop and a.b/c stay)
_PATH = re.compile(r"(?<![\w.~])~?/[^\s'\",;:()]*")


@dataclass(frozen=True)
class MappingView:
    """The site being mapped and its figures from mapping/status; None: not heard yet."""

    site: str
    scans: int | None = None
    rejected: int | None = None
    area: float | None = None  # m², rounded to 0.1


@dataclass(frozen=True)
class SiteView:
    """The active site ('' none, or site/status not heard) and its mapping, for the state."""

    name: str = ''
    mapping: MappingView | None = None


def site_name(value) -> bool:
    """Return True for a text that is a site name (a final line break is no part of one)."""
    return isinstance(value, str) and '\n' not in value and valid_name(value)


def name_refusal(arg: str, value) -> str | None:
    """Return why args.<arg> is not a site name, or None."""
    return None if site_name(value) else NAME_RULE.format(arg)


def flag_refusal(arg: str, value) -> str | None:
    """Return why args.<arg> is not a JSON boolean, or None."""
    return None if isinstance(value, bool) else FLAG_RULE.format(arg)


def clean(message) -> str:
    """Return the first line of a stack message, each path token cut to its last part."""
    lines = message.strip().splitlines() if isinstance(message, str) else []
    return _PATH.sub(_last_part, lines[0].strip()) if lines else ''


def _last_part(match) -> str:
    return os.path.basename(match.group(0).rstrip('/')) or '/'


def busy_refusal(
    nav: str,
    recording: bool,
    docking: str,
    docking_source: str,
    charge: str,
    mapping: str | None,
    changing: bool,
    tags: bool,
    patrol: bool = False,
) -> str | None:
    """Return why the active site may not change now (the first rule that matches), or None."""
    # docking: the docking/status word ('' stale or not heard), which names every phase;
    # docking_source (control/status) and charge (the driver's charge_state) see some phases
    # only, and stand in for a docking/status that is not heard. patrol: a dock patrol runs,
    # also between its steps (off the dock before the route, the route done before docking)
    charging = charge_refusal(charge)
    rules = (
        (patrol, PATROL),
        (nav in ROUTE_RUNNING, ROUTE),
        (recording, RECORDING),
        (docking in DOCKING_STATES or bool(docking_source), DOCKING),
        (charging is not None, charging),
        (mapping is not None, MAPPING.format(mapping)),
        (changing, CHANGING),
        (tags, TAGS),
    )
    return next((refusal for hit, refusal in rules if hit), None)


def route_count(directory: str) -> int:
    """Return how many routes list_routes finds in directory, never thinned."""
    try:
        return sum(1 for name in os.listdir(directory) if file_refusal(name) is None)
    except OSError:
        return 0


def site_entry(sites_dir: str, site: str, active: bool) -> dict:
    """Return what list_sites tells of one site: map (and its time), routes, charging point."""
    layout = SiteLayout(sites_dir, site)
    entry = {'site': site, 'active': active, 'map': False}
    try:
        if os.path.isfile(layout.map_yaml):
            entry.update(map=True, mapped=round(os.path.getmtime(layout.map_yaml), 3))
    except OSError:  # removed meanwhile: no map
        pass
    entry['routes'] = route_count(layout.routes)
    entry['dock'] = os.path.isfile(os.path.join(layout.root, DOCK_FILE))
    return entry


def thinned(entries: list, room: int) -> list:
    """Return entries without their last inactive ones until the answer's data fits room."""
    sizes = [len(encode_json(entry)) + 1 for entry in entries]  # each with its comma
    total = len(encode_json({'data': []})) - 1 + sum(sizes)  # one comma less than entries
    out = list(entries)
    for index in range(len(out) - 1, -1, -1):
        if total <= room:
            break
        if not out[index]['active']:
            total -= sizes[index]
            del out[index]
    return out


def site_list(sites_dir: str, active: str, room: int = ANSWER_ROOM) -> tuple:
    """Return (the number of sites, their entries by name, thinned to room; active kept)."""
    try:
        names = [name for name in list_sites(sites_dir) if site_name(name)]
    except OSError:
        names = []
    entries = [site_entry(sites_dir, name, name == active) for name in names]
    return len(entries), thinned(entries, room)


def site_dir(sites_dir: str, site: str) -> str:
    """Return the directory of a site (a valid name) under sites_dir."""
    return os.path.join(expand(sites_dir), site)


def trash_path(sites_dir: str, site: str) -> str | None:
    """Return a free path in the trash for site: <site>, else <site>-1 ...; None when none."""
    trash = os.path.join(expand(sites_dir), TRASH)
    for n in range(SUFFIXES):
        path = os.path.join(trash, site if n == 0 else f'{site}-{n}')
        if not os.path.lexists(path):
            return path
    return None


def route_refusal(site: str, sites_dir: str, remembered, loaded_in) -> str | None:
    """Return why nav_start and nav_resume may not run the follower's route in site, or None."""
    # loaded_in: the active site when navigation/waypoints last came; '' once the site changed
    # since (the follower holds a route of another map, maybe one that navigation/set_path gave
    # it: docking, the planner), None before any came. remembered: the real path of the route
    # the path loader remembers (core/routes.remembered_route), or None.
    if not site:
        return None
    if loaded_in is not None and loaded_in != site:  # no route of this site loaded since
        return OTHER_ROUTE.format(site)
    if remembered is None:
        return None
    routes = os.path.realpath(os.path.join(site_dir(sites_dir, site), 'routes'))
    inside = remembered.startswith(routes + os.sep) and os.path.isfile(remembered)
    return None if inside else OTHER_ROUTE.format(site)


def site_fields(view: SiteView) -> dict:
    """Return the state fields site and, while it is mapped, mapping with the figures heard."""
    fields = {'site': view.name}
    mapping = view.mapping
    if mapping is not None:
        figures = {'site': mapping.site}
        for key in ('scans', 'rejected', 'area'):
            value = getattr(mapping, key)
            if value is not None:
                figures[key] = value
        fields['mapping'] = figures
    return fields
