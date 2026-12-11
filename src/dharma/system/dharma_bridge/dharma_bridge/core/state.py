"""State, welcome and beacon JSON from plain snapshots, in the words the app reads."""

from __future__ import annotations

from dataclasses import dataclass
import math

from dharma_bridge.core.charge import charge_task
from dharma_bridge.core.controller import ControllerView, controller_fields
from dharma_bridge.core.docking import DockingView, docking_fields
from dharma_bridge.core.patrol import PatrolView, patrol_fields
from dharma_bridge.core.sites import SiteView, site_fields
from dharma_bridge.core.tags import tag_fields

FIELD_WORDS = {'blind': 'stale'}  # the app has no word for a blind field: show it as no scan
SOURCE_WORDS = {  # dock_origin: the map starts on the pile; origin (map = odom) stays as it is
    'pose_estimate': 'Pose Estimate',
    'dock': 'Dock',
    'dock_origin': 'Dock origin',
    'carried_over': 'Carried over',
}
LOAD_FIGURES = ('cpu', 'gpu', 'ram', 'ram_used', 'ram_total', 'temp')  # SystemLoad of the app


@dataclass(frozen=True)
class ControlView:
    """control/status in words: mode auto | remote, field off | clear | ... | blind."""

    mode: str
    remote_source: str
    estop: bool
    estop_reasons: tuple
    armed: bool
    field: str
    docking_source: str = ''  # the docking source while docking drives in AUTO


@dataclass(frozen=True)
class NavView:
    """navigation/status: the state name, waypoint count, message and pause reasons."""

    state: str
    count: int
    message: str
    reasons: tuple = ()  # pause_reasons: operator, estop, remote, localization, battery, ...


@dataclass(frozen=True)
class LocalizationView:
    """localization/status: none | localized | uncertain, the last correction source, why."""

    state: str
    source: str
    message: str = ''  # what localization says: why not localized, what it waits for


@dataclass(frozen=True)
class Battery:
    """Battery figures; None or NaN when unknown."""

    pct: float | None = None
    v: float | None = None
    a: float | None = None
    temp: float | None = None


@dataclass(frozen=True)
class HealthView:
    """health/status: ok and its issues."""

    ok: bool
    issues: tuple = ()


@dataclass(frozen=True)
class Load:
    """The robot computer: busy and used [%], memory [GB], hottest zone [C]; None: unknown."""

    cpu: float | None = None
    gpu: float | None = None
    ram: float | None = None
    ram_used: float | None = None
    ram_total: float | None = None
    temp: float | None = None


@dataclass(frozen=True)
class Speed:
    """Patrol speed: target, min and max [m/s]."""

    target: float
    min: float
    max: float


@dataclass(frozen=True)
class Trip:
    """Trip meter: distance [m], moving time [s], speeds [m/s], since [s since the epoch]."""

    m: float
    s: float
    v: float
    avg: float
    max: float
    since: float = 0.0


@dataclass(frozen=True)
class Snapshot:
    """Everything one state message reports; source is the bridge's own remote source."""

    seq: int
    source: str
    control: ControlView | None = None
    nav: NavView | None = None
    localization: LocalizationView | None = None
    pose: tuple | None = None
    battery: Battery | None = None
    cmd: tuple | None = None
    health: HealthView | None = None
    speed: Speed | None = None
    trip: Trip | None = None
    recording: bool = False
    site: SiteView | None = None  # the active site and its mapping; None: no sites
    tags: tuple | None = None  # TagView of the active site's tags; None: site/tags not heard
    tags_seen: tuple = ()  # the names of the tags the camera sees now (none: absent)
    issues: tuple = ()  # the bridge's own problems, e.g. a stale control status
    control_stale: bool = False  # control/status older than drive.status_timeout_sec
    load: Load | None = None  # the robot computer; None while not sampled
    charge: str = ''  # the driver's charge_state; '' when not read
    docking: DockingView | None = None  # docking/status; None: no docking_node or stale
    patrol: PatrolView | None = None  # the last dock patrol; None: none since the bridge started
    layers: dict | None = None  # the session's layers: lidar, map, field with their states
    controller: ControllerView | None = None  # navigation/controller; None: not heard
    body_height: float | None = None  # m; None: left out (no topic, or not due)
    side_camera: dict | None = None  # the side-camera status; None: left out


def known(value) -> bool:
    """Return True for a finite number."""
    return isinstance(value, (int, float)) and math.isfinite(value)


def figures(obj, names: tuple, digits: int = 3) -> dict:
    """Return the finite numeric attributes of obj, rounded to digits decimals."""
    out = {}
    for name in names:
        value = getattr(obj, name)
        if known(value):
            out[name] = round(float(value), digits)
    return out


def nav_word(nav: NavView) -> str:
    """Return the app's word for a navigation state."""
    if nav.state == 'INACTIVE':
        return 'NAV_INACTIVE' if nav.count else 'NO_PATH'
    return nav.state


def localization_word(view: LocalizationView) -> str:
    """Return the app's text for localization: none, the source, or its SOURCE_WORDS word."""
    if view.state == 'none':
        return 'none'
    return SOURCE_WORDS.get(view.source, view.source or 'localized')


def control_fields(control: ControlView | None, source: str, stale: bool = False) -> dict:
    """Return mode, estop and field; remote only while this bridge's source drives."""
    if control is None:  # same keys; 'control' says that the rest is not known
        return {
            'control': 'unknown',
            'mode': 'auto',
            'remote_source': '',
            'docking_source': '',
            'armed': False,
            'estop': False,
            'estop_reasons': [],
            'field': 'stale',
        }
    own = control.mode == 'remote' and control.remote_source == source
    return {
        'control': 'stale' if stale else 'ok',
        'mode': 'remote' if own else 'auto',
        'remote_source': control.remote_source,
        'docking_source': control.docking_source,
        'armed': control.armed,
        'estop': control.estop,
        'estop_reasons': list(control.estop_reasons),
        'field': FIELD_WORDS.get(control.field, control.field),
    }


def health_fields(snap: Snapshot) -> dict:
    """Return the health object: issues (the bridge's first), then the computer's figures."""
    issues = list(snap.issues)
    if snap.control is None:
        issues.append('no control status')
    health = snap.health
    out = {'ok': bool(health and health.ok) and not issues}
    out['issues'] = issues + list(health.issues if health else ())
    if snap.load is not None:  # one decimal; a figure that is not known is left out
        out.update(figures(snap.load, LOAD_FIGURES, 1))
    return out


def state_json(snap: Snapshot) -> dict:
    """Return the M_RS_NA_1 state object."""
    state = {'seq': snap.seq, **control_fields(snap.control, snap.source, snap.control_stale)}
    if snap.charge:
        state['charge'] = snap.charge
    if charge_task(snap.charge):  # the robot's own program drives: the field gates nothing
        state['field'] = 'off'
    nav = snap.nav
    state.update(nav=nav_word(nav) if nav else 'NAV_INACTIVE', nav_msg=nav.message if nav else '')
    loc = snap.localization or LocalizationView('none', '')
    state.update(localization=localization_word(loc), loc_msg=loc.message)
    if snap.site is not None:
        state.update(site_fields(snap.site))
    state.update(tag_fields(snap.tags))
    if snap.tags_seen:
        state['tags_seen'] = list(snap.tags_seen)
    if snap.pose is not None and all(known(v) for v in snap.pose):
        state['pose'] = [round(float(v), 3) for v in snap.pose]
    if snap.battery is not None:
        state['battery'] = figures(snap.battery, ('pct', 'v', 'a', 'temp'))
    if snap.cmd is not None:
        state['cmd'] = [round(float(v), 3) if known(v) else 0.0 for v in snap.cmd]
    state['health'] = health_fields(snap)
    if snap.speed is not None:
        state['speed'] = figures(snap.speed, ('target', 'min', 'max'))
    if snap.trip is not None:
        trip = figures(snap.trip, ('m', 's', 'v', 'avg', 'max'))
        if known(snap.trip.since) and snap.trip.since > 0:
            trip['since'] = float(snap.trip.since)
        state['trip'] = trip
    state['recording'] = snap.recording
    state.update(_dock_and_layers(snap))
    state.update(controller_fields(snap.controller))
    return state


def _dock_and_layers(snap: Snapshot) -> dict:
    """Return the docking, dock patrol, layer, body height and side camera fields known."""
    out = {}
    if snap.docking is not None:
        out['docking'] = docking_fields(snap.docking)
    if snap.patrol is not None:
        out['dock_patrol'] = patrol_fields(snap.patrol)
    if snap.layers is not None:
        out['layers'] = snap.layers
    if snap.body_height is not None:
        out['body_height'] = snap.body_height
    if snap.side_camera is not None:
        out['side_camera'] = snap.side_camera
    return out


def welcome_json(
    name, robot, commands, robot_commands, limits, version: str, cameras=(), video=None,
    layers=(),
    controller: ControllerView | None = None,
) -> dict:  # fmt: skip
    """Return the session open confirmation; video (the WebRTC offer) only when given."""
    welcome = {
        'name': name,
        'robot': robot,
        'commands': list(commands),
        'robot_commands': list(robot_commands),
        'limits': [float(v) for v in limits],
        'cameras': list(cameras),
    }
    if video is not None:
        welcome['video'] = video
    welcome['layers'] = list(layers)  # what a stream selection may want besides the cameras
    fields = controller_fields(controller)  # the status goes with the state only
    welcome.update(controllers=fields['controllers'], controller=fields['controller'])
    welcome['version'] = version
    return welcome


def beacon_json(name: str, robot: str, in_use_by: str, mode: str, battery) -> dict:
    """Return the discovery beacon (clear text, nothing secret in it)."""
    beacon = {'t': 'beacon', 'name': name, 'secured': True, 'in_use_by': in_use_by}
    beacon['mode'] = mode
    if known(battery):
        beacon['battery'] = round(battery)
    beacon.update(robot=robot, protocol=2)
    return beacon
