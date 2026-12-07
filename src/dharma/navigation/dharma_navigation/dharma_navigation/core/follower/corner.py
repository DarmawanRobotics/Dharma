"""With sectors of the safety scan without data, an omni robot turns only in place at corners."""

from __future__ import annotations

import math

import numpy as np

from dharma_navigation.core.config.follower import ApproachConfig
from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.path.route import Route
from dharma_utils.math import Pose2D, angle_diff

CORNER_YAW = math.radians(10.0)  # the route this far off the robot's heading: a corner
TANGENT = 0.1  # m of route over which the local heading is taken
AFTER = 0.3  # m of route past the corner over which the heading of the next leg is taken
STEP = 0.05  # m between the route positions searched for the next corner
ARRIVED = 0.005  # m short of the corner: stop there and turn (on the line of the next leg)
MIN_YAW_RATE = 0.1  # rad/s, so the last degrees still converge


class CornerTurn:
    """Drive to the next corner keeping the heading, turn in place onto the next leg, go on."""

    def __init__(self, config: ApproachConfig):
        self.config = config
        self.after: float | None = None  # heading (rad) of the leg past the corner it stands at
        self.until = -math.inf  # arc length (m) up to which path shift stays on the route

    def reset(self):
        """Forget the corners (no directions without data, a new route or a restart)."""
        self.after, self.until = None, -math.inf

    def near(self, route: Route, s: float, yaw: float, reach: float) -> bool:
        """Return True while a corner is within reach, turning at one or within reach past it."""
        busy = self.after is not None or s < self.until
        return busy or self.corner(route, s, yaw, reach) is not None

    @staticmethod
    def corner(route: Route, s: float, yaw: float, reach: float) -> float | None:
        """Return the arc length of the first place within reach whose heading is a corner."""
        for ahead in np.arange(s, min(s + reach, route.length) + 1e-9, STEP):
            heading = route.chord_heading(ahead, ahead + TANGENT)
            if abs(angle_diff(heading, yaw)) > CORNER_YAW:
                return float(ahead)
        return None

    def step(
        self, route: Route, s: float, pose: Pose2D, command: Command, speed: float, reach: float
    ) -> Command:
        """Return command while no corner is within reach; else drive to it, turn, go on."""
        tolerance = math.radians(self.config.yaw_tolerance_deg)
        if self.after is not None and abs(angle_diff(self.after, pose.yaw)) >= tolerance:
            return self._turn(angle_diff(self.after, pose.yaw))
        at = self.corner(route, s, pose.yaw, reach)
        # past a corner it drives on without strafing until it has speed: speeding up from rest,
        # the shaper would turn a small sideways correction into a mostly sideways creep
        onward = command if s >= self.until else Command(command.vx, 0.0, command.wz)
        if at is None:
            self.after = None
            return onward
        after = route.chord_heading(at + TANGENT, at + TANGENT + AFTER)
        if self.after is not None and abs(angle_diff(after, self.after)) < CORNER_YAW:
            return onward  # turned at this corner: drive on along the next leg
        ahead = self._ahead(route, at, after, pose)
        if ahead < ARRIVED:
            self.after, self.until = after, at + reach
            return self._turn(angle_diff(after, pose.yaw))
        self.after = None
        cfg = self.config
        return Command(min(speed, max(cfg.min_speed, cfg.kp_xy * ahead)), 0.0, 0.0)

    @staticmethod
    def _ahead(route: Route, at: float, after: float, pose: Pose2D) -> float:
        """Return how far ahead (m) the robot's heading line meets the line of the next leg."""
        x, y = route.point_at(at + TANGENT + AFTER / 2.0)
        cross = math.sin(after - pose.yaw)
        if abs(cross) < 1e-6:
            return 0.0  # a turn back onto itself: turn where it stands
        return ((x - pose.x) * math.sin(after) - (y - pose.y) * math.cos(after)) / cross

    def _turn(self, error: float) -> Command:
        cfg = self.config
        if abs(error) < math.radians(cfg.yaw_tolerance_deg):
            return Command()
        rate = min(max(abs(cfg.kp_yaw * error), MIN_YAW_RATE), cfg.max_yaw_rate)
        return Command(0.0, 0.0, math.copysign(rate, error))
