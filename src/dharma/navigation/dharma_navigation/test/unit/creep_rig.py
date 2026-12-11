"""A rig whose robot creeps while it turns in place, as much as the model or less, and a mux."""

from __future__ import annotations

import math

import numpy as np
from rig import Rig
from sim import block, step

from dharma_control.core.config import FieldConfig
from dharma_control.core.field import ProtectiveField
from dharma_navigation.core.avoidance import AvoidanceOut
from dharma_navigation.core.config.follower import ApproachConfig, FollowerConfig
from dharma_navigation.core.config.shift import MakeRoomConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.follower.state import Inputs, PoseInput, ScanInput
from dharma_navigation.core.path.route import Route
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D
from dharma_utils.robot import Footprint, Limits, RobotProfile
from dharma_utils.safety import MIN_TURN_RATE, KnownFreeConfig

FP = Footprint(front=0.4, rear=0.4, half_width=0.28)
CREEP = Limits(
    max_vx=0.8, max_vy=0.4, max_wz=1.0, max_accel=0.5, max_decel=0.6,
    turn_forward_left=0.13, turn_forward_right=0.18, turn_settle_time=0.7,
)  # fmt: skip
ROBOT = RobotProfile(footprint=FP, limits=CREEP)
END = 1.0  # the route ends here facing right (-90 deg)
WALL = END + FP.front + 0.15  # a wall across, 0.15 m ahead of the front edge at the end
MAKING = 'making room to turn'


def route(yaw: float = -math.pi / 2.0) -> Route:
    points = [RoutePoint(0.1 * i, 0.0, 0.0) for i in range(10)] + [RoutePoint(END, 0.0, yaw)]
    return Route.from_points(points)


def config(enabled=True, known_free=False, tolerance=0.2, **make_room) -> FollowerConfig:
    return FollowerConfig(
        require_localization=False,
        approach=ApproachConfig(position_tolerance=tolerance, yaw_tolerance_deg=5.0),
        make_room=MakeRoomConfig(enabled=enabled, **make_room),
        known_free=KnownFreeConfig(enabled=known_free),
    )


def wall() -> np.ndarray:
    return block(WALL, WALL + 0.1, -1.5, 1.5)


def making(decision) -> bool:
    return MAKING in decision.report.message


class CreepRig(Rig):
    """The rig with a robot that walks on while it turns in place, and the mux's turn check."""

    def __init__(self, *args, share=1.0, seed=None, bias=0.0, **kwargs):
        super().__init__(*args, **kwargs)
        self.creep, self.drift, self.settle, self.measured = 0.0, 0.0, 0.0, Command()
        self.unknown = None  # UnseenSpace in the robot frame (known-free rule)
        self.unknown_lost = False  # safety_unseen missing or stale: scan.unknown None
        self.share = share  # of the modelled creep each turn walks (None: drawn per turn)
        self.rng = np.random.RandomState(seed)
        self.bias = bias  # m/s to the left while it turns right (the S10 in the trial)
        self.turning = False
        margin = math.radians(self.config.safety.yaw_margin_deg)
        self.field = ProtectiveField(self.robot, FieldConfig(yaw_margin=margin))
        self.gaps, self.mux_cuts = [], []

    def scan(self) -> ScanInput:
        out = super().scan()
        unknown = None if self.unknown_lost else self.unknown
        return ScanInput(out.points, out.blocked, out.age, out.centres, out.unseen, unknown)

    def inputs(self) -> Inputs:
        pose, avoidance = PoseInput(self.pose, self.pose_age), self.avoidance
        if self.emergency_zone is not None:
            avoidance = AvoidanceOut(emergency=self.frontal())
        return Inputs(self.t, self.dt, pose, self.scan(), avoidance, 0.0, self.measured)

    def tick(self, move: bool = True):
        decision = self.follower.tick(self.inputs())
        self.decisions.append(decision)
        c = self._mux(decision.command or Command())
        self.commands.append(c)
        if abs(c.wz) > 0.01 and c.speed < 0.05:  # a turn in place: the legs walk it on
            if not self.turning:
                share = self.rng.uniform() if self.share is None else self.share
                vx, _ = self.robot.limits.turn_creep(c.wz)
                self.creep, self.turning = share * vx, True
                self.drift = share * self.bias if c.wz < 0.0 else 0.0
            self.settle = self.robot.limits.turn_settle_time
            scale = min(1.0, abs(c.wz) / MIN_TURN_RATE)  # no slower than the model has it
            walk = (self.creep * scale, self.drift * scale)
        else:
            self.turning = False
            self.settle -= self.dt  # it goes on after the turn, whatever is commanded
            walk = (self.creep, 0.0) if self.settle > 0.0 else (0.0, 0.0)
        self.measured = Command(c.vx + walk[0], c.vy + walk[1], c.wz)
        self.pose = step(self.pose, self.measured.vx, self.measured.vy, c.wz, self.dt)
        self.gaps.append(self.gap())
        self.t += self.dt
        return decision

    def _mux(self, c: Command) -> Command:
        """Return c with the mux's turn check (ProtectiveField) applied; remember any cut."""
        if abs(c.wz) < 1e-9 or not len(self.obstacles):
            return c
        wz = self.field._rotation(c.wz, self.pose.inverse().apply(self.obstacles))
        if abs(wz - c.wz) > 1e-9:
            self.mux_cuts.append((self.t, c.wz, wz))
        return Command(c.vx, c.vy, wz)

    def gap(self) -> float:
        """Return the distance (m) of the nearest obstacle from the footprint."""
        if not len(self.obstacles):
            return math.inf
        local = self.pose.inverse().apply(self.obstacles)
        ex = np.maximum(np.maximum(local[:, 0] - FP.front, -FP.rear - local[:, 0]), 0.0)
        ey = np.maximum(np.abs(local[:, 1]) - FP.half_width, 0.0)
        return float(np.min(np.hypot(ex, ey)))


def rig_at_the_end(cfg=None, robot=ROBOT, yaw=-math.pi / 2.0, **kwargs) -> CreepRig:
    rig = CreepRig(route(yaw), cfg or config(), robot=robot, **kwargs)
    rig.pose = Pose2D(END - 0.02, 0.0, 0.0)
    rig.obstacles = wall()
    assert rig.follower.start(rig.pose)[0]
    return rig
