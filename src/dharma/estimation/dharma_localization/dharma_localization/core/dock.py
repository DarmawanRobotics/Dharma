"""On the charging pile: the driver's words, the inputs and when the robot rests there."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os

from dharma_localization.core.config import DockConfig
from dharma_utils.io import expand
from dharma_utils.math import Pose2D

WORDS = ('idle', 'docking', 'charging', 'line_charging', 'undocking', 'error')  # Driver Contract
CHARGING = 'charging'  # on the pile; line_charging is a cable, never the pile
STALE_PAUSE_SEC = 1.0  # odometry stale this long pauses a stay on the pile; longer ends it


def charge_word(data: str) -> str | None:
    """Return the Driver Contract word of a charge_state (None: not one of its words)."""
    word = data.strip().lower()
    return word if word in WORDS else None


def site_of(tags_path: str, sites_dir: str) -> str:
    """Return the site whose folder holds the tags file (first folder under sites_dir), or ''."""
    if not tags_path or not sites_dir:
        return ''
    root = os.path.realpath(expand(sites_dir))
    path = os.path.realpath(expand(tags_path))
    if not path.startswith(root + os.sep):
        return ''
    parts = path[len(root) + 1 :].split(os.sep)
    return parts[0] if len(parts) > 1 else ''


@dataclass(frozen=True)
class DockView:
    """The active site of site/status, its docked pose (None: none) and what holds its frame."""

    site: str
    pose: Pose2D | None
    frame: str = ''  # what already holds the site's map frame ('' : nothing, a new site)


def site_frame(has_map: bool, routes: int, tags: int, charging_point: bool) -> str:
    """Return what already holds a site's map frame: its map, routes, tags ('' : nothing)."""
    held = (('a map', has_map), (f'{routes} route{"s" * (routes != 1)}', routes > 0),
            (f'{tags} surveyed tag{"s" * (tags != 1)}', tags > 0),
            ('a charging point', charging_point))  # fmt: skip
    return ', '.join(name for name, has in held if has)


def view_of(status) -> DockView:
    """Return the DockView of a SiteStatus (a non-finite docked pose is none)."""
    pose = Pose2D(status.dock_x, status.dock_y, status.dock_yaw) if status.has_dock_pose else None
    frame = site_frame(status.has_map or status.mapping, status.routes, status.tags,
                       status.has_charging_point)  # fmt: skip
    return DockView(status.site, pose if pose is not None and pose.is_finite() else None, frame)


@dataclass(frozen=True)
class Facts:
    """One look at the inputs: site/status, the tags file, charge_state and the odometry."""

    view: DockView | None  # None: no site/status yet
    tags_site: str  # the site of the active tags file ('' : none)
    word: str | None  # the last charge_state word (None: none yet, or not a contract word)
    heard: bool  # a charge_state arrived
    alive: bool  # its publisher is there (read while the word is charging)
    odometry: str  # why the odometry is not fresh ('' : fresh)

    @property
    def site(self) -> str:
        """Return the site whose docked pose applies: site/status agrees with the tags file."""
        view = self.view
        return view.site if view is not None and view.site and view.site == self.tags_site else ''

    @property
    def pose(self) -> Pose2D | None:
        """Return the docked pose that applies now, or None."""
        return self.view.pose if self.site else None

    def charge_off(self) -> str:
        """Return why charge_state does not put the robot on its pile ('' : charging, alive)."""
        if self.word != CHARGING or not self.alive:
            word = self.word if self.word != CHARGING else None
            return f'charge_state is {word or "unknown"}'
        return ''

    def off_pile(self) -> str:
        """Return why the robot is not on its pile now ('' : charging, alive and fresh)."""
        return self.charge_off() or self.odometry


@dataclass
class Episode:
    """One stay on the pile: charging, its publisher alive and the odometry fresh throughout."""

    sites: tuple  # (site of site/status, site of the tags file)
    pose: Pose2D | None  # the docked pose seen last (a cleared pose keeps it)
    anchor: Pose2D  # odom->base at the start of the settle window
    since: float  # start of the settle window
    windows: int = 0  # settled windows so far
    settled: bool = False  # the current window settled
    refused: bool = False  # a fix was refused: no other try in this stay
    recorded: bool = False  # a record of the docked pose was tried
    skipped: bool = False  # auto_record could not take the pose (logged once a stay)
    stale_since: float | None = None  # the odometry went stale then: a pause of the window


@dataclass(frozen=True)
class Step:
    """What one tick changed: a window settled (the first of its stay?), a stay ended."""

    settled: bool = False
    first: bool = False
    ended: str = ''  # why a stay with a settled window ended ('' : none)


class Pile:
    """Whether the robot rests on its charging pile: stays and their settle windows."""

    def __init__(self):
        self.episode: Episode | None = None
        self.overridden = False  # an explicit localization on the pile: no fix until it leaves
        self.moved = ''  # why the last window started over (the start logs it)

    @property
    def settled(self) -> bool:
        """Return True while the current window has settled."""
        return self.episode is not None and self.episode.settled

    def left(self, now: float, cfg: DockConfig) -> float:
        """Return the seconds of settling left (settle_sec while not on the pile)."""
        ep = self.episode
        if ep is None:
            return cfg.settle_sec
        return 0.0 if ep.settled else max(0.0, cfg.settle_sec - (now - ep.since))

    def step(self, now: float, facts: Facts, odom_base: Pose2D | None, cfg: DockConfig) -> Step:
        """Follow one tick: start, settle, pause, restart a window or end the stay."""
        sites = (facts.view.site if facts.view else None, facts.tags_site)
        pose = facts.view.pose if facts.view else None
        off, ended = facts.charge_off(), ''
        if off:
            self.overridden = False  # off the pile, or nobody says it is on it
        stale = facts.odometry or ('odometry not ready' if odom_base is None else '')
        ep = self.episode
        if ep is not None:
            why = off or changed(ep, sites, pose)
            if why:
                ended, ep = self.end(why), None
            elif stalled(ep, now, stale):  # the robot did not leave: an explicit pose holds
                overridden = self.overridden
                ended, ep, self.overridden = self.end(stale), None, overridden
                self.moved = stale
        if off or stale:
            return Step(ended=ended)
        if ep is None:
            ep = self.episode = Episode(sites, pose, odom_base, now)
        if pose is not None:
            ep.pose = pose
        if ep.stale_since is not None:  # back within STALE_PAUSE_SEC: the pause does not count
            ep.since += 0.0 if ep.settled else now - ep.stale_since
            ep.stale_since = None
        if not still(ep.anchor, odom_base, cfg):
            ep.anchor, ep.since, ep.settled = odom_base, now, False
            self.moved = 'the robot moved on the pile'
            return Step(ended=ended)
        if ep.settled or now - ep.since < cfg.settle_sec:
            return Step(ended=ended)
        ep.settled, ep.windows = True, ep.windows + 1
        return Step(True, ep.windows == 1, ended)

    def end(self, reason: str) -> str:
        """End the stay (reset, restart); return reason when a window had settled, else ''."""
        ep, self.episode, self.overridden = self.episode, None, False
        return reason if ep is not None and ep.windows > 0 else ''


def stalled(ep: Episode, now: float, stale: str) -> bool:
    """Return True once the odometry has been stale longer than STALE_PAUSE_SEC (else a pause)."""
    if not stale:
        return False
    if ep.stale_since is None:
        ep.stale_since = now
    return now - ep.stale_since > STALE_PAUSE_SEC


def still(anchor: Pose2D, odom_base: Pose2D, cfg: DockConfig) -> bool:
    """Return True while odom->base stays within still_m and still_deg of the window start."""
    moved = anchor.between(odom_base)
    turned = math.degrees(abs(moved.yaw))
    return math.hypot(moved.x, moved.y) <= cfg.still_m and turned <= cfg.still_deg


def changed(ep: Episode, sites: tuple, pose: Pose2D | None) -> str:
    """Return why the stay no longer holds: another site or docked pose ('' : the same)."""
    if sites != ep.sites:
        return 'site changed'
    if pose is not None and pose != ep.pose:
        return 'docked pose changed'
    return ''
