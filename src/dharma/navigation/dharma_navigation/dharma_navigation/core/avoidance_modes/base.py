"""Avoidance modes: how the path tracker passes obstacles, every mode registered by name."""

from __future__ import annotations

from typing import ClassVar

from dharma_navigation.core.avoidance.base import AvoidanceOut
from dharma_navigation.core.controllers.base import Command, PathController, TrackRequest
from dharma_utils.plugins import Registry
from dharma_utils.robot import RobotProfile


class AvoidanceMode:
    """Base class of avoidance modes; the defaults track the route and pass nothing."""

    # refused on a robot that cannot move sideways (checked against robot.kinematics)
    needs_strafe: ClassVar[bool] = False
    # the follower holds the robot while navigation/avoidance is missing or stale
    needs_avoidance: ClassVar[bool] = True

    def __init__(self, robot: RobotProfile):
        self.robot = robot

    def reset(self):
        """Forget internal state (new route, restart)."""

    def shifts(self, controller: PathController) -> bool:
        """Return True when the tracker passes obstacles by path shift (sliding sideways)."""
        return False

    def command(
        self, controller: PathController, request: TrackRequest, avoidance: AvoidanceOut | None
    ) -> Command:
        """Return the command for this tick (request.obstacles: scan points, map frame)."""
        return controller.update(request)


AVOIDANCE_MODES: Registry[AvoidanceMode] = Registry('dharma.avoidance_modes', AvoidanceMode)
