"""A creeping robot held by an EMERGENCY on a straight route, for the retreat tests."""

from __future__ import annotations

import math

from creep_rig import FP, ROBOT, CreepRig
import numpy as np
from rig import person, sector_scan

from dharma_control.core.command import Command as MuxCommand
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import ProtectiveField
from dharma_control.core.scan import ScanData, ScanMonitor
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.shift import PathShiftConfig, RetreatConfig
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D
from dharma_utils.safety import KnownFreeConfig, UnseenSpace

LINE = Route.from_points([RoutePoint(0.1 * i, 0.0, 0.0) for i in range(41)])
START = Pose2D(1.0, 0.0, 0.0)
ZONE = (0.8, 60.0)  # avoidance's emergency: within 0.8 m of base_link, a 60 deg cone ahead
GAP = 0.15  # the posts ahead stand this far beyond the front edge
X = FP.front + GAP + 0.08  # the centre of a post ahead
FRONT_RIGHT, FRONT_LEFT, AHEAD = (X, -0.25), (X, 0.25), (X, 0.0)


def config(enabled=True, known_free=True, **retreat) -> FollowerConfig:
    return FollowerConfig(
        require_localization=False,
        path_shift=PathShiftConfig(emergency_slide=False),  # as on the S10: EMERGENCY holds all
        retreat=RetreatConfig(enabled=enabled, **retreat),
        known_free=KnownFreeConfig(enabled=known_free),
    )


def post(x: float, y: float, at: Pose2D = START) -> np.ndarray:
    """A post (a child, 0.16 m across) at x, y in the frame of at, as map points."""
    return at.apply(person(x, y, r=0.08, n=12))


def rig_with(obstacles, cfg=None, robot=ROBOT, controller='holonomic') -> CreepRig:
    rig = CreepRig(LINE, cfg or config(), robot=robot, controller=controller)
    rig.pose = START
    rig.obstacles = obstacles
    rig.emergency_zone = ZONE
    rig.unknown = unseen(8.0)  # the known-free rule on, everything near known free
    assert rig.follower.start(rig.pose)[0]
    return rig


def retreating(decision) -> bool:
    return 'EMERGENCY: retreating' in decision.report.message


def ended(decision) -> bool:
    return 'EMERGENCY: retreated' in decision.report.message


def starts(rig) -> int:
    """Return how many retreats started."""
    flags = [retreating(d) for d in rig.decisions]
    return sum(1 for i, f in enumerate(flags) if f and (i == 0 or not flags[i - 1]))


def retreat_commands(rig) -> list:
    """Return the commands of the ticks that were retreating."""
    return [c for d, c in zip(rig.decisions, rig.commands) if retreating(d)]


def direction_deg(start: Pose2D, end: Pose2D) -> float:
    """Return the direction moved (deg from straight back of start, +: left)."""
    local = start.inverse().apply(np.array([[end.x, end.y]]))[0]
    return math.degrees(math.atan2(local[1], -local[0]))


def unseen(behind: float, rear_deg: float = 90.0) -> UnseenSpace:
    """Unseen space from behind (m from base_link) rear_deg or more off straight ahead."""
    n = 360
    angles = -math.pi + (np.arange(n) + 0.5) * 2.0 * math.pi / n
    ranges = np.where(np.abs(np.degrees(angles)) >= rear_deg, behind, 8.0)
    return UnseenSpace.of(FP, -math.pi, 2.0 * math.pi / n, ranges, 8.0)


class Mux:
    """The control mux's protective field on a perfect 72-sector view of the rig's obstacles."""

    def __init__(self):
        self.field = ProtectiveField(ROBOT, FieldConfig())

    def limit(self, rig: CreepRig, command):
        local = rig.pose.inverse().apply(rig.obstacles) if len(rig.obstacles) else np.zeros((0, 2))
        data = sector_scan(local, 72)
        monitor = ScanMonitor('base_link', FieldConfig())
        scan = ScanData('base_link', 0.0, data.angle_min, data.angle_increment, 8.0, data.ranges)
        assert monitor.update(scan, 0.0) == ''
        command = MuxCommand(command.vx, command.vy, command.wz)
        return self.field.limit(command, monitor.view(0.0, 0.0), remote=False)
