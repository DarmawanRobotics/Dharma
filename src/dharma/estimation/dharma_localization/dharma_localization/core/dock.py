"""On the charging pile: when the robot rests there, what the start does, fixes and records."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import os

from dharma_localization.core.config import DockConfig
from dharma_localization.core.estimator import State
from dharma_utils.io import expand
from dharma_utils.math import Pose2D, angle_diff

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


class Start(Enum):
    """The start decision of assume_start_origin with dock.enabled."""

    WAIT = 'wait'
    DOCK = 'dock'  # resting on the pile: the docked pose
    PILE_ORIGIN = 'pile_origin'  # resting on the pile, no docked pose: the map starts here
    NONE = 'none'  # away from the pile of a site with a docked pose: not localized
    ODOM_ORIGIN = 'odom_origin'  # away from the pile, no docked pose: map = odom (as before)


@dataclass(frozen=True)
class StartPlan:
    """A start decision and the status message that goes with it."""

    action: Start
    message: str = ''


def not_docked(site: str) -> str:
    """Return the status of a start away from the pile of a site with a docked pose."""
    return (
        f'not localized: {site} has a docked pose and the robot is not on its dock: '
        "dock it (the robot's dock command), or set a pose estimate"
    )


def plan_start(elapsed: float, wait_sec: float, facts: Facts, settled: bool, left: float,
               topic: str) -> StartPlan:  # fmt: skip
    """Decide the start: wait, the docked pose, the map at the pile or at odom, or none."""
    wait = waiting(facts, elapsed >= wait_sec, settled, left, topic)
    if wait:
        return StartPlan(Start.WAIT, wait)
    pose = facts.pose
    if settled:
        return StartPlan(Start.PILE_ORIGIN if pose is None else Start.DOCK)
    if pose is not None:
        return StartPlan(Start.NONE, not_docked(facts.view.site))
    return StartPlan(Start.ODOM_ORIGIN)


def waiting(facts: Facts, late: bool, settled: bool, left: float, topic: str) -> str:
    """Return what the start waits for ('' : it decides now); the deadline ends most waits."""
    view, charging = facts.view, facts.word == CHARGING
    if view is None:
        return 'starting: waiting for site/status (site_manager_node)'
    if not view.site and not late:
        return 'starting: waiting for the site'
    if view.site and view.site != facts.tags_site:
        return f'starting: waiting for the tags file of {view.site}'
    if settled or late or (facts.heard and not charging):
        return ''  # resting on the pile, the deadline passed, or another word: away from it
    if charging and facts.alive:
        return f'starting: settling on the dock ({left:.1f} s)'
    return f'starting: waiting for charge_state on {topic}'


@dataclass(frozen=True)
class FixPlan:
    """Whether a settled window applies the docked pose, and how far it moves the robot."""

    apply: bool
    correction_m: float = 0.0
    correction_deg: float = 0.0
    limit_m: float = math.inf
    limit_deg: float = math.inf
    large: bool = False  # above warn_m / warn_deg

    def refusal(self, site: str) -> str:
        """Return the status message of a refused fix."""
        return (
            f'resting on a dock {self.correction_m:.2f} m / {self.correction_deg:.1f} deg from '
            f"{site}'s docked pose: not re-anchored (cable charging? another dock?): "
            'set a pose estimate, or reset to localize on the dock'
        )


def plan_fix(pose: Pose2D, believed: Pose2D | None, sigma_xy: float, sigma_yaw: float,
             cfg: DockConfig) -> FixPlan:  # fmt: skip
    """Plan the fix of a settled window: always while NONE, else within the limits (or 3 sigma)."""
    if believed is None:
        return FixPlan(True)
    correction_m = pose.distance(believed)
    correction_deg = math.degrees(abs(angle_diff(pose.yaw, believed.yaw)))
    limit_m, limit_deg = math.inf, math.inf
    if cfg.max_correction_m > 0.0:
        limit_m = max(cfg.max_correction_m, 3.0 * sigma_xy)
    if cfg.max_correction_deg > 0.0:
        limit_deg = max(cfg.max_correction_deg, 3.0 * math.degrees(sigma_yaw))
    apply = correction_m <= limit_m and correction_deg <= limit_deg
    large = correction_m > cfg.warn_m or correction_deg > cfg.warn_deg
    return FixPlan(apply, correction_m, correction_deg, limit_m, limit_deg, large)


def should_record(facts: Facts, ep: Episode | None, state: State, cfg: DockConfig) -> bool:
    """Return True when a settled stay records the pose: the site has none and never had."""
    return (
        cfg.auto_record
        and ep is not None
        and ep.settled
        and not ep.recorded
        and ep.pose is None
        and bool(facts.site)
        and facts.pose is None
        and state is State.LOCALIZED
    )


def record_refusal(facts: Facts, settled: bool, left: float, state: State, source: str,
                   sigmas: tuple, busy: bool) -> str:  # fmt: skip
    """Return why localization/record_dock_pose cannot record now ('' : it can)."""
    view = facts.view
    if view is None or not view.site:
        return 'no site loaded'
    off, (sigma_xy, sigma_yaw) = facts.off_pile(), sigmas
    uncertain = f'sigma {sigma_xy:.2f} m, {math.degrees(sigma_yaw):.1f} deg'
    checks = (
        (facts.tags_site != view.site, f"the tags file is not {view.site}'s yet"),
        (off.startswith('charge_state'), f'not on the dock: {off}'),
        (bool(off), off),
        (not settled, f'settling on the dock: {left:.1f} s left'),
        (state is State.NONE, 'not localized'),
        (state is State.UNCERTAIN, f'localization uncertain ({uncertain}): localize first'),
        (
            source == 'dock' and view.pose is not None,
            'localized from the docked pose itself: set a pose estimate or show a tag first',
        ),
        (busy, 'a docked pose is being recorded'),
    )
    return next((message for refused, message in checks if refused), '')
