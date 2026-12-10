"""Path controllers: one interface, every implementation registered by name."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field, replace
import math
from typing import ClassVar

import numpy as np

from dharma_navigation.core.config.plugins import NoConfig
from dharma_navigation.core.path.route import Route
from dharma_utils.math import Pose2D, clamp_abs
from dharma_utils.plugins import Registry
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import UnseenSpace


@dataclass(frozen=True)
class Bias:
    """Reactive avoidance applied on top of path tracking."""

    heading_offset: float = 0.0
    yaw_rate_bias: float = 0.0


@dataclass(frozen=True)
class Command:
    """Body velocity: forward and sideways (m/s), yaw rate (rad/s)."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0

    @property
    def speed(self) -> float:
        """Linear speed (m/s)."""
        return math.hypot(self.vx, self.vy)

    def scaled(self, factor: float) -> Command:
        """Return the command with the translation scaled (the yaw rate kept)."""
        return Command(self.vx * factor, self.vy * factor, self.wz)


@dataclass(frozen=True)
class ControllerLimits:
    """What the robot can do and its body, from the robot profile, and the control period."""

    max_vx: float = 0.8
    max_vy: float = 0.4  # 0: cannot move sideways
    max_wz: float = 1.0
    period_sec: float = 0.05
    max_accel: float = 0.5
    max_decel: float = 0.6
    front: float = 0.40  # body rectangle around base_link (m), as robot.footprint
    rear: float = 0.40
    half_width: float = 0.28

    @classmethod
    def of(cls, robot: RobotProfile, period_sec: float) -> ControllerLimits:
        """Return the limits and the body of a robot profile (max_vy 0 unless it strafes)."""
        lim, body = robot.limits, robot.footprint
        return cls(
            lim.max_vx, lim.max_vy if robot.can_strafe else 0.0, lim.max_wz, period_sec,
            lim.max_accel, lim.max_decel, body.front, body.rear, body.half_width,
        )  # fmt: skip


@dataclass(frozen=True)
class TrackRequest:
    """Everything a controller needs for one update."""

    route: Route
    s: float
    pose: Pose2D
    speed: float
    dt: float
    offset: float = 0.0
    bias: Bias = Bias()
    obstacles: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))  # robot frame
    unseen: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    """The points of obstacles that stand for directions without scan data (robot frame)."""
    unknown: UnseenSpace | None = None
    """Known-free rule: where space is not known free (None: rule off)."""


class PathController(ABC):
    """Base class of path-following controllers."""

    Config: ClassVar[type] = NoConfig
    strafes: ClassVar[bool] = False
    # passes obstacles itself (request.obstacles): the tracker runs no path shift and no
    # reactive bending for it, and needs no navigation/avoidance; the guard and the field stay
    avoids: ClassVar[bool] = False

    def __init__(self, config=None, limits: ControllerLimits | None = None):
        self.config = config if config is not None else self.Config()
        self.limits = limits or ControllerLimits()
        self.debug: dict = {}
        self.planned: np.ndarray | None = None  # (N, 2) map frame: the poses it drives next
        self.status: dict | None = None  # small JSON values the robot state reports
        # m, +left: the line beside the route a controller that avoids itself drives on; the
        # follower measures off path and progress from it once the robot comes near it (at most
        # path_shift.max_lead ahead of the robot, as path shift's offset)
        self.lane = 0.0
        # rad, +left: the heading error its last command turns toward (None: it does not say);
        # the follower raises a turn in place toward it (turn.pivot_min_rate)
        self.heading_error: float | None = None

    @classmethod
    def unavailable(cls) -> str | None:
        """Return why this controller cannot run on this computer (a missing library), or None."""
        return None

    def reset(self):
        """Forget internal state (new route, restart)."""
        self.debug = {}
        self.planned = None
        self.lane = 0.0
        self.heading_error = None

    def idle(self, seconds: float):
        """Ticks went by without it (a pause, a hold, another phase): seconds of them, > 0."""
        # a controller that times a plan by its own clock (neupan) moves it on; the rest ignore it
        return None

    def update(self, request: TrackRequest) -> Command:
        """Return the command for this tick, avoidance biases applied."""
        self.heading_error = None  # compute() of a controller that knows it sets it
        offset = request.bias.heading_offset
        if self.strafes or offset == 0.0:
            command = self.compute(request)
        else:
            # a steering controller holds the robot's heading at the path heading; rotating
            # its view of the heading by -offset turns the direction of travel by +offset
            pose = request.pose
            turned = Pose2D(pose.x, pose.y, pose.yaw - offset)
            command = self.compute(replace(request, pose=turned))
        if self.strafes and offset != 0.0:
            command = steered(command, offset)
        return replace(command, wz=command.wz + request.bias.yaw_rate_bias)

    @abstractmethod
    def compute(self, request: TrackRequest) -> Command:
        """Return the nominal command toward the (offset) route."""

    def clamp_wz(self, wz: float) -> float:
        """Limit a yaw rate to the robot's."""
        return clamp_abs(wz, self.limits.max_wz)


CONTROLLERS: Registry[PathController] = Registry('dharma.controllers', PathController)


def steered(command: Command, offset: float) -> Command:
    """Return a strafing command that drives the avoidance heading (robot frame), same speed."""
    speed = command.speed
    travel = math.pi if command.vx < 0.0 else 0.0
    heading = travel + offset
    return Command(speed * math.cos(heading), speed * math.sin(heading), command.wz)


def carrot(request: TrackRequest, distance: float) -> np.ndarray:
    """Return the point distance metres ahead on the offset route."""
    return request.route.shifted_point(request.s + distance, request.offset)


def to_body(pose: Pose2D, point: np.ndarray) -> tuple[float, float]:
    """Return a map point in the robot frame."""
    dx, dy = point[0] - pose.x, point[1] - pose.y
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return c * dx + s * dy, -s * dx + c * dy
