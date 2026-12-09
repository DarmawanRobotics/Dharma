"""What charging-point docking reads in one tick: pose, localization, site, navigation, robot."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_navigation.core.docking.state import PoseInput
from dharma_navigation.core.follower.state import FollowerState
from dharma_navigation.core.planning.session import PlannerState
from dharma_utils.math import Pose2D

WORDS = ('idle', 'docking', 'charging', 'line_charging', 'undocking', 'error')  # Driver Contract
IDLE_WORD = 'idle'
CABLE_WORD = 'line_charging'  # charging by cable: never the dock, nothing to follow


@dataclass(frozen=True)
class LocView:
    """localization/status: localized (LOCALIZED or UNCERTAIN) and its message."""

    localized: bool
    message: str = ''


@dataclass(frozen=True)
class SiteView:
    """site/status: the active site ('' none), its map, mapping, its charging point (map)."""

    name: str
    has_map: bool = False
    mapping: bool = False
    point: Pose2D | None = None


@dataclass(frozen=True)
class NavView:
    """navigation/status and when it was received (monotonic s)."""

    state: FollowerState
    count: int
    message: str
    pauses: tuple[str, ...]
    received: float


@dataclass(frozen=True)
class PlannerView:
    """planner/status: the state, the goal asked for, and when it was received (monotonic s)."""

    state: PlannerState
    goal: Pose2D
    message: str
    received: float


@dataclass(frozen=True)
class PointInputs:
    """Everything one tick of charging-point docking reads."""

    now: float
    pose: PoseInput | None = None  # base_link in map (localization/pose) and its age
    loc: LocView | None = None  # None: no localization/status yet
    estop: bool = False
    remote: bool = False
    armed: bool = True
    charging: bool | None = None  # the battery charges (or is full); None: no fresh state
    word: str | None = None  # charge_state; None: no driver topic or nothing heard yet
    site: SiteView | None = None  # None: no site/status yet
    nav: NavView | None = None  # navigation/status, while going only
    planner: PlannerView | None = None
    adopt: bool = True  # the tag docking rests: the robot's own program may be taken over
