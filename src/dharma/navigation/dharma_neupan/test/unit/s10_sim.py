"""Offline scenarios without a robot: a corridor, a box, a kinematic robot at 10 Hz."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from dharma_navigation.core.controllers.base import ControllerLimits, TrackRequest
from dharma_navigation.core.path.route import Route
from dharma_neupan.geometry import body_distance
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D

# DEEP Robotics Lynx S10 Pro (dharma_robots s10): 0.84 x 0.46 m, omni; a cruise of 0.4 m/s
S10 = ControllerLimits(
    max_vx=1.0, max_vy=0.4, max_wz=1.0, period_sec=0.1, max_accel=0.5, max_decel=0.5,
    front=0.42, rear=0.42, half_width=0.23,
)  # fmt: skip
SECTORS = (
    360  # perception's safety scan (safety.num_sectors; 72 by default): the nearest return of each
)


def straight_route(length: float, spacing: float = 0.1) -> Route:
    """Return a straight route along +x from the origin."""
    xs = np.arange(0.0, length + 1e-9, spacing)
    return Route.from_points([RoutePoint(float(x), 0.0, 0.0, 0.0) for x in xs])


def wall(x0: float, y0: float, x1: float, y1: float, step: float = 0.01) -> np.ndarray:
    """Return points along a segment."""
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
    return np.column_stack((np.linspace(x0, x1, n), np.linspace(y0, y1, n)))


def box(x0: float, y0: float, x1: float, y1: float) -> np.ndarray:
    """Return the outline of an axis-aligned box."""
    return np.vstack(
        (wall(x0, y0, x1, y0), wall(x1, y0, x1, y1), wall(x1, y1, x0, y1), wall(x0, y1, x0, y0))
    )


def corridor(length: float, width: float) -> np.ndarray:
    """Return the two walls of a corridor along +x, centred on y = 0."""
    h = width / 2.0
    return np.vstack((wall(-1.0, -h, length + 1.0, -h), wall(-1.0, h, length + 1.0, h)))


def sector_scan(
    world: np.ndarray, pose: Pose2D, sectors: int = SECTORS, reach: float = 8.0, edges: bool = True
):
    """Return the robot-frame points of a sector scan (as the follower's safety scan)."""
    # per sector its nearest range at the sector's centre and both edges
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    rel = world - (pose.x, pose.y)
    local = np.column_stack((c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]))
    ranges = np.hypot(local[:, 0], local[:, 1])
    inc = 2.0 * math.pi / sectors
    index = np.floor((np.arctan2(local[:, 1], local[:, 0]) + math.pi) / inc).astype(int) % sectors
    nearest = np.full(sectors, np.inf)
    np.minimum.at(nearest, index, ranges)
    out = []
    for i in np.flatnonzero(nearest < reach):
        centre = -math.pi + (i + 0.5) * inc
        for a in (centre, centre - inc / 2.0, centre + inc / 2.0) if edges else (centre,):
            out.append((nearest[i] * math.cos(a), nearest[i] * math.sin(a)))
    return np.array(out) if out else np.zeros((0, 2))


def raw_scan(world: np.ndarray, pose: Pose2D, reach: float = 8.0, step_deg: float = 1.0):
    """Return the robot-frame points a 2D LiDAR sees: the nearest return every step_deg."""
    return sector_scan(world, pose, round(360.0 / step_deg), reach, edges=False)


def clearance(world: np.ndarray, pose: Pose2D, limits: ControllerLimits = S10) -> float:
    """Return the gap between the body at pose and the nearest true obstacle point (m)."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    rel = world - (pose.x, pose.y)
    local = np.column_stack((c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]))
    return float(body_distance(local, limits.front, limits.rear, limits.half_width).min())


@dataclass
class Run:
    """What one scenario did."""

    poses: list = field(default_factory=list)
    commands: list = field(default_factory=list)
    clearances: list = field(default_factory=list)
    solve_ms: list = field(default_factory=list)
    oks: list = field(default_factory=list)

    @property
    def min_clearance(self) -> float:
        """Return the smallest gap of the body to the world over the run."""
        return min(self.clearances)


def drive(
    controller, route: Route, world: np.ndarray, speed: float = 0.4, dt: float = 0.1,
    seconds: float = 60.0, until=None, start: Pose2D | None = None, scan=sector_scan,
) -> Run:  # fmt: skip
    """Drive a kinematic robot with the controller's (vx, vy, wz) at 1/dt Hz along route."""
    pose = start or Pose2D(0.0, 0.0, 0.0)
    run = Run()
    controller.reset()
    for _ in range(int(seconds / dt)):
        s = min(max(pose.x, 0.0), route.length)  # the route runs along +x
        points = scan(world, pose)
        request = TrackRequest(route, s, pose, speed, dt, 0.0, obstacles=points)
        command = controller.update(request)
        run.commands.append(command)
        status = controller.status or {}
        run.solve_ms.append(status.get('solve_ms'))
        run.oks.append(status.get('ok'))
        yaw = pose.yaw + command.wz * dt
        c, sn = math.cos(yaw), math.sin(yaw)
        pose = Pose2D(
            pose.x + (command.vx * c - command.vy * sn) * dt,
            pose.y + (command.vx * sn + command.vy * c) * dt,
            yaw,
        )
        run.poses.append(pose)
        run.clearances.append(clearance(world, pose))
        if until is not None and until(pose):
            break
    return run
