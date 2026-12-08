"""On the charging pile: the driver's words, the inputs and when the robot rests there."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os

from dharma_localization.core.config import DockConfig
from dharma_utils.io import expand
from dharma_utils.math import Pose2D

WORDS = ('idle', 'docking', 'charging', 'undocking', 'error')  # the Driver Contract's charge_state
CHARGING = 'charging'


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
    """The active site of site/status and its docked pose (None: it has none)."""

    site: str
    pose: Pose2D | None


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

    def off_pile(self) -> str:
        """Return why the robot is not on its pile now ('' : charging, alive and fresh)."""
        if self.word != CHARGING or not self.alive:
            word = self.word if self.word != CHARGING else None
            return f'charge_state is {word or "unknown"}'
        return self.odometry


@dataclass
class Episode:
    """One stay on the pile: charging, its publisher alive and the odometry fresh throughout."""

    sites: tuple  # (site of site/status, site of the tags file)
    pose: Pose2D | None  # the docked pose seen last (a cleared pose keeps it)
    anchor: Pose2D  # odom->base at the start of the settle window
    since: float  # start of the settle window
    windows: int = 0  # settled windows so far
    settled: bool = False  # the current window settled
    overridden: bool = False  # an explicit localization meanwhile: no fix until it leaves
    refused: bool = False  # a fix was refused: no other try in this stay
    recorded: bool = False  # a record of the docked pose was tried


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
        """Follow one tick: start, settle, restart a window or end the stay."""
        sites = (facts.view.site if facts.view else None, facts.tags_site)
        pose = facts.view.pose if facts.view else None
        off, ended = facts.off_pile(), ''
        ep = self.episode
        if ep is not None:
            why = off or changed(ep, sites, pose)
            if why:
                ended, ep = self.end(why), None
        if off or odom_base is None:
            return Step(ended=ended)
        if ep is None:
            ep = self.episode = Episode(sites, pose, odom_base, now)
        if pose is not None:
            ep.pose = pose
        if not still(ep.anchor, odom_base, cfg):
            ep.anchor, ep.since, ep.settled = odom_base, now, False
            return Step(ended=ended)
        if ep.settled or now - ep.since < cfg.settle_sec:
            return Step(ended=ended)
        ep.settled, ep.windows = True, ep.windows + 1
        return Step(True, ep.windows == 1, ended)

    def end(self, reason: str) -> str:
        """End the stay (reset, restart); return reason when a window had settled, else ''."""
        ep, self.episode = self.episode, None
        return reason if ep is not None and ep.windows > 0 else ''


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
