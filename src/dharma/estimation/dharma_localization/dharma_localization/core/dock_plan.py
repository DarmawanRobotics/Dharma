"""On the charging pile: what the start does, whether a settled rest fixes, when it records."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from dharma_localization.core.config import DockConfig
from dharma_localization.core.dock import CHARGING, Episode, Facts
from dharma_localization.core.estimator import State
from dharma_utils.math import Pose2D, angle_diff


class Start(Enum):
    """The start decision of assume_start_origin with dock.enabled."""

    WAIT = 'wait'
    DOCK = 'dock'  # resting on the pile: the docked pose
    PILE_ORIGIN = 'pile_origin'  # resting on the pile of a new site: the map starts here
    FRAMED = 'framed'  # resting on the pile, no docked pose, a frame held: map = odom
    NONE = 'none'  # away from the pile of a site with a docked pose: not localized
    ODOM_ORIGIN = 'odom_origin'  # away from the pile, no docked pose: map = odom (as before)


@dataclass(frozen=True)
class StartPlan:
    """A start decision and the status message that goes with it."""

    action: Start
    message: str = ''


CIRCULAR = {  # sources that never become the docked pose: they come from it, or are unverified
    'dock': 'localized from the docked pose itself',
    'carried_over': 'localized from a pose carried over an odometry restart',
}
UNVERIFIED = 'carried_over'  # a settled rest re-anchors it without the correction limits
ON_OR_ENTERING = ('docking', 'error')  # on or entering the pile, maybe (S10 error: no current)
RESTARTED_START = (
    'not localized: the odometry restarted before the start decided (map = odom only from the '
    'first odometry): set a pose estimate'
)


def not_docked(site: str) -> str:
    """Return the status of a start away from the pile of a site with a docked pose."""
    return (
        f'not localized: {site} has a docked pose and the robot is not on its dock: '
        "dock it (the robot's dock command), or set a pose estimate"
    )


def framed(site: str, frame: str) -> str:
    """Return the status of a start on the pile of a site whose frame is held, no docked pose."""
    return (
        f'map = odom: {site} has {frame} but no docked pose, so the pile is not its origin '
        'and is not recorded: set a pose estimate, or assume_origin if map = odom is its frame'
    )


def origin_message(site: str, record: bool) -> str:
    """Return the status of a map that starts on the pile."""
    if not site:
        return 'map origin on the dock (no site loaded)'
    if record:
        return f'map origin on the dock ({site} had no docked pose: recording 0, 0, 0)'
    return f'map origin on the dock ({site} has no docked pose)'


def plan_start(elapsed: float, wait_sec: float, facts: Facts, settled: bool, left: float,
               topic: str) -> StartPlan:  # fmt: skip
    """Decide the start: wait, the docked pose, the map at the pile or at odom, or none."""
    wait = waiting(facts, elapsed >= wait_sec, settled, left, topic)
    if wait:
        return StartPlan(Start.WAIT, wait)
    pose, view = facts.pose, facts.view
    if settled and pose is not None:
        return StartPlan(Start.DOCK)
    if settled and view.frame:  # its frame was made elsewhere: the pile is not its origin
        return StartPlan(Start.FRAMED, framed(view.site, view.frame))
    if settled:
        return StartPlan(Start.PILE_ORIGIN)
    if pose is not None:
        return StartPlan(Start.NONE, not_docked(view.site))
    return StartPlan(Start.ODOM_ORIGIN)


def waiting(facts: Facts, late: bool, settled: bool, left: float, topic: str) -> str:
    """Return what the start waits for ('' : it decides now); the robot on its pile never late."""
    return site_wait(facts, late) or pile_wait(facts, late, settled, left, topic)


def site_wait(facts: Facts, late: bool) -> str:
    """Return what the start waits for first: site/status, a site, the tags file of the site."""
    view = facts.view
    if view is None:
        return 'starting: waiting for site/status (site_manager_node)'
    if not view.site and not late:
        return 'starting: waiting for the site'
    if view.site and view.site != facts.tags_site:
        return f'starting: waiting for the tags file of {view.site}'
    return ''


def pile_wait(facts: Facts, late: bool, settled: bool, left: float, topic: str) -> str:
    """Return what the start waits for on the pile ('' : it decides now)."""
    word = facts.word
    if settled:
        return ''  # resting on the pile
    if word == CHARGING and facts.alive:  # on the pile: a settled window decides, no deadline
        return f'starting: settling on the dock ({left:.1f} s)'
    if word in ON_OR_ENTERING:  # the pile, perhaps: never map = odom there
        return f'starting: charge_state is {word}: waiting for charging (on the dock) or idle'
    if late or (facts.heard and word != CHARGING):
        return ''  # the deadline passed, or another word: away from the pile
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
            f"{site}'s docked pose: not re-anchored (another dock? a cable reported as "
            'charging?): set a pose estimate, or reset to localize on the dock'
        )


def plan_fix(pose: Pose2D, believed: Pose2D | None, sigma_xy: float, sigma_yaw: float,
             cfg: DockConfig, source: str = '') -> FixPlan:  # fmt: skip
    """Plan the fix of a settled window: always while NONE or carried over, else within limits."""
    if believed is None:
        return FixPlan(True)
    correction_m = pose.distance(believed)
    correction_deg = math.degrees(abs(angle_diff(pose.yaw, believed.yaw)))
    limit_m, limit_deg = math.inf, math.inf
    if cfg.max_correction_m > 0.0 and source != UNVERIFIED:
        limit_m = max(cfg.max_correction_m, 3.0 * sigma_xy)
    if cfg.max_correction_deg > 0.0 and source != UNVERIFIED:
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


def unrecordable(source: str, sigmas: tuple, cfg: DockConfig) -> str:
    """Return why auto_record may not take the pose ('' : it may): its source, its sigmas."""
    sigma_xy, sigma_deg = sigmas[0], math.degrees(sigmas[1])
    if source in CIRCULAR:
        return CIRCULAR[source]
    if sigma_xy > cfg.record_max_sigma_xy or sigma_deg > cfg.record_max_sigma_yaw_deg:
        return (
            f'sigma {sigma_xy:.2f} m, {sigma_deg:.1f} deg: above dock.record_max_sigma_xy '
            f'({cfg.record_max_sigma_xy:.2f} m) or dock.record_max_sigma_yaw_deg '
            f'({cfg.record_max_sigma_yaw_deg:.1f} deg)'
        )
    return ''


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
            source in CIRCULAR,
            f'{CIRCULAR.get(source)}: set a pose estimate or show a tag first',
        ),
        (busy, 'a docked pose is being recorded'),
    )
    return next((message for refused, message in checks if refused), '')
