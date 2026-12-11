"""Follower states, the transitions between them and the data the follower exchanges."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import Enum
from functools import cached_property

import numpy as np

from dharma_navigation.core.avoidance.base import AvoidanceOut
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.scan import NO_POINTS, SectorView, StaticView
from dharma_utils.math import Pose2D
from dharma_utils.safety import UnseenSpace


class FollowerState(Enum):
    """What the follower does; the values are the NavigationStatus constants."""

    INACTIVE = 0
    JOINING = 1
    FOLLOWING = 2
    APPROACHING = 3
    DWELLING = 4
    PAUSED = 5
    BLOCKED = 6
    OFF_PATH = 7
    GOAL_REACHED = 8
    FAILED = 9


S = FollowerState
MOVING = frozenset({S.JOINING, S.FOLLOWING, S.APPROACHING, S.DWELLING})
HALTED = frozenset({S.PAUSED, S.BLOCKED})
DONE = frozenset({S.OFF_PATH, S.GOAL_REACHED, S.FAILED})
_START = HALTED | {S.JOINING, S.FOLLOWING, S.APPROACHING}
_NEXT = {
    S.INACTIVE: _START,
    S.JOINING: HALTED | DONE | {S.FOLLOWING},
    S.FOLLOWING: HALTED | DONE | {S.APPROACHING, S.DWELLING, S.JOINING},
    S.APPROACHING: HALTED | DONE | {S.DWELLING, S.FOLLOWING, S.JOINING},
    S.DWELLING: HALTED | DONE | {S.FOLLOWING, S.JOINING},
    S.PAUSED: MOVING | HALTED | DONE,
    S.BLOCKED: MOVING | HALTED | DONE,
    S.OFF_PATH: _START,
    S.GOAL_REACHED: _START,
    S.FAILED: _START,
}
ALLOWED: dict[FollowerState, frozenset] = {
    state: frozenset(nxt | {state, S.INACTIVE, S.FAILED}) for state, nxt in _NEXT.items()
}
"""Allowed changes of the reported state; every state may stop (INACTIVE) or fail."""


class TransitionError(RuntimeError):
    """A state change the transition table does not allow (a bug)."""


def check_transition(old: FollowerState, new: FollowerState):
    """Raise TransitionError unless old -> new is allowed."""
    if new not in ALLOWED[old]:
        raise TransitionError(f'{old.name} -> {new.name} is not allowed')


class StopEventKind(Enum):
    """StopPointEvent constants."""

    ARRIVED = 0
    INSPECTED = 1
    DEPARTED = 2
    SKIPPED = 3


@dataclass(frozen=True)
class StopEvent:
    """Something that happened at a stop point."""

    kind: StopEventKind
    index: int
    pose: Pose2D
    dwell_sec: float
    message: str = ''


@dataclass(frozen=True)
class ScanInput:
    """The 360 deg safety scan: obstacle points (robot frame), no data at all, age (s)."""

    points: np.ndarray
    blocked: bool
    age: float
    centres: np.ndarray | None = None
    unseen: np.ndarray | None = None  # points where the scan has no data (in points too)
    unknown: UnseenSpace | None = None  # known-free rule: where space is not known free
    still: StaticView | None = None  # the seen obstacles split by perception/safety_moving

    @staticmethod
    def of(view: SectorView, blocked: bool, age: float, unknown=None, still=None) -> ScanInput:
        """Build from a sector view: every direction without data counts as an obstacle."""
        unseen = view.unseen
        points, centres = np.vstack((view.points, unseen)), np.vstack((view.centres, unseen))
        return ScanInput(points, blocked, age, centres, unseen, unknown, still)

    @cached_property
    def moving(self) -> ScanInput:
        """This scan without the obstacles known static (itself without the split)."""
        # every rule of today applies to it: without perception/safety_moving it is all of them
        still = self.still
        if still is None:
            return self
        unseen = NO_POINTS if self.unseen is None else self.unseen
        points = np.vstack((still.moving_points, unseen))
        centres = None if self.centres is None else np.vstack((still.moving_centres, unseen))
        return ScanInput(points, self.blocked, self.age, centres, self.unseen, self.unknown)

    @property
    def static_points(self) -> np.ndarray:
        """The obstacle points known static (sector centres and edges; none without the split)."""
        return NO_POINTS if self.still is None else self.still.points

    @property
    def static_centres(self) -> np.ndarray:
        """The sector centres of the obstacles known static (none without the split)."""
        return NO_POINTS if self.still is None else self.still.centres

    @property
    def guard_points(self) -> np.ndarray:
        """Points the motion guard checks (the sector centres when known)."""
        return self.points if self.centres is None else self.centres

    @property
    def seen_obstacles(self) -> np.ndarray:
        """The obstacle points without those of the directions without data (they come last)."""
        points = self.points
        return points if self.unseen is None else points[: len(points) - len(self.unseen)]

    @property
    def seen_points(self) -> np.ndarray:
        """The guard points without those of the directions without data (they come last)."""
        points = self.guard_points
        return points if self.unseen is None else points[: len(points) - len(self.unseen)]


@dataclass(frozen=True)
class PoseInput:
    """The robot pose from TF and how old it is (s; negative: from the future)."""

    pose: Pose2D
    age: float


@dataclass(frozen=True)
class Inputs:
    """Everything the follower reads in one control tick."""

    now: float
    dt: float
    pose: PoseInput | None = None
    scan: ScanInput | None = None
    avoidance: AvoidanceOut | None = None
    avoidance_age: float = float('inf')
    twist: Command | None = None

    def static_rule(self, enabled: bool) -> Inputs:
        """Return the inputs with the scan's static split only while the static rule is on."""
        scan = self.scan
        if enabled or scan is None or scan.still is None:
            return self
        return replace(self, scan=replace(scan, still=None))  # every obstacle moving


@dataclass(frozen=True)
class Report:
    """navigation/status content."""

    state: FollowerState
    message: str = ''
    pause_reasons: tuple[str, ...] = ()
    index: int = 0
    count: int = 0
    remaining: float = 0.0
    cross_track: float = 0.0


@dataclass(frozen=True)
class Decision:
    """The outcome of one tick: the command to publish (None: nothing) and what to report."""

    command: Command | None
    report: Report
    events: list[StopEvent] = field(default_factory=list)
    inspect: tuple[int, int] | None = None
    debug: dict = field(default_factory=dict)
