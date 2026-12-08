"""A robot, navigation, a planner and the robot's own charging program around PointDocking."""

from __future__ import annotations

from dataclasses import replace
import math

from dharma_navigation.core.config.docking import DockingConfig
from dharma_navigation.core.docking.control import DockLimits
from dharma_navigation.core.docking.point import PointDocking
from dharma_navigation.core.docking.point_inputs import (
    LocView,
    NavView,
    PlannerView,
    PointInputs,
    SiteView,
)
from dharma_navigation.core.docking.state import D, PoseInput
from dharma_navigation.core.follower.state import FollowerState as F
from dharma_navigation.core.planning.session import ACTIVE
from dharma_navigation.core.planning.session import PlannerState as P
from dharma_utils.io import RoutePoint
from dharma_utils.math import Pose2D

DT = 0.05
SPEED = 1.0  # m/s of the fake navigation
POINT = Pose2D(4.0, 1.0, math.pi / 2.0)  # the site's charging point, facing +y
BASE = DockingConfig()  # no hooks: a robot without a charging program (M20)
S10 = replace(BASE, hooks=replace(BASE.hooks, start_charge=('robot/dock',),
                                  stop_charge=('robot/undock',)))  # fmt: skip
PROGRAMS = {  # what the robot's program reports after the hooks: (delay s, charge_state)
    'start_charge': [(1.0, 'docking'), (3.0, 'charging')],
    'stop_charge': [(0.5, 'undocking'), (2.0, 'idle')],
}


def charging_point(config: DockingConfig, **values) -> DockingConfig:
    return replace(config, charging_point=replace(config.charging_point, **values))


class Program:
    """The robot's own charging program: charge_state words over time."""

    def __init__(self):
        self.word, self.steps = 'idle', []

    def run(self, now: float, steps):
        self.steps, at = [], now
        for delay, word in steps:
            at += delay
            self.steps.append((at, word))

    def tick(self, now: float):
        while self.steps and self.steps[0][0] <= now + 1e-9:
            self.word = self.steps.pop(0)[1]


class PointRig:
    """Ticks PointDocking; navigation drives the robot, its commands turn it, hooks run."""

    def __init__(self, start: Pose2D, config: DockingConfig = S10, has_map: bool = False):
        self.config = config
        self.docking = PointDocking(config, DockLimits(0.8, 0.4, 1.0))
        self.pose, self.now = start, 0.0
        self.site = SiteView('lobby', has_map, False, POINT)
        self.loc = LocView(True, 'localized')
        self.program, self.reports_word, self.battery = Program(), True, None
        self.estop = self.remote = False
        self.armed = self.moves = self.adopt = True
        self.pose_age, self.end_yaw_error = 0.02, 0.0  # navigation ends this far off the yaw
        self.hook_answers, self.call_answers, self.programs = {}, {}, dict(PROGRAMS)
        self.nav, self.route, self.index, self.nav_message = F.INACTIVE, [], 0, ''
        self.pauses: tuple[str, ...] = ()
        self.planner, self.goal, self.planner_message = P.IDLE, Pose2D(), ''
        self.answers: list[tuple] = []  # answers of the last tick's calls, given next tick
        self.calls, self.paths, self.hooks, self.decisions, self.commands = [], [], [], [], []

    # ------------------------------------------------------------------ what docking reads

    def word(self) -> str | None:
        return self.program.word if self.reports_word else None

    def inputs(self) -> PointInputs:
        going = self.docking.state is D.GOING
        nav = NavView(self.nav, len(self.route), self.nav_message, self.pauses, self.now)
        planner = PlannerView(self.planner, self.goal, self.planner_message, self.now)
        return PointInputs(
            self.now, PoseInput(self.pose, self.pose_age), self.loc, self.estop, self.remote,
            self.armed, self.battery, self.word(), self.site, nav if going else None, planner,
            self.adopt,
        )  # fmt: skip

    def dock(self, refusal: str = '') -> tuple[bool, str]:
        return self.docking.dock(self.inputs(), refusal)

    def undock(self) -> tuple[bool, str]:
        return self.docking.undock(self.inputs())

    # ------------------------------------------------------------------ the fake world

    def drive(self):
        """Navigation moves the robot SPEED along its route; at its end GOAL_REACHED."""
        if self.nav is not F.FOLLOWING or not self.moves or not self.route:
            return
        budget = SPEED * DT
        while budget > 0.0 and self.index < len(self.route):
            wp = self.route[self.index]
            gap = math.hypot(wp.x - self.pose.x, wp.y - self.pose.y)
            if gap <= budget:
                self.pose, budget = Pose2D(wp.x, wp.y, wp.yaw), budget - gap
                self.index += 1
            else:
                f, p = budget / gap, self.pose
                self.pose = Pose2D(p.x + f * (wp.x - p.x), p.y + f * (wp.y - p.y), wp.yaw)
                budget = 0.0
        if self.index >= len(self.route):
            end = self.route[-1]
            self.pose = Pose2D(end.x, end.y, end.yaw + self.end_yaw_error)
            self.nav = F.GOAL_REACHED
            if self.planner in ACTIVE:
                self.planner = P.ARRIVED

    def make(self, call):
        """Do what a navigation call does; its answer comes in the next tick."""
        self.calls.append(call.kind)
        ok, message = self.call_answers.get(call.kind, (True, f'{call.kind} ok'))
        if ok:
            getattr(self, f'on_{call.kind}')(call.payload)
        if call.ticket:
            self.answers.append((call.ticket, ok, message))

    def on_go_to(self, payload):
        self.planner, self.goal = P.FOLLOWING, Pose2D(*payload)
        here = RoutePoint(self.pose.x, self.pose.y, self.pose.yaw)
        self.route, self.index = [here, RoutePoint(*payload)], 0
        self.nav = F.FOLLOWING

    def on_cancel_plan(self, payload):
        if self.planner in ACTIVE:
            self.planner, self.nav = P.CANCELLED, F.INACTIVE

    def on_set_path(self, payload):
        self.paths.append(list(payload))
        self.route, self.index = list(payload), 0

    def on_start(self, payload):
        self.nav, self.index = F.FOLLOWING, 0

    def on_stop(self, payload):
        self.nav = F.INACTIVE

    # ------------------------------------------------------------------ the loop

    def tick(self):
        for ticket, ok, message in self.answers:
            self.docking.on_call(ticket, ok, message, self.now)
        self.answers = []
        self.program.tick(self.now)
        self.drive()
        decision = self.docking.tick(self.inputs())
        self.decisions.append(decision)
        for call in decision.calls:
            self.make(call)
        if decision.hooks is not None:
            group = decision.hooks.group
            self.hooks.append(group)
            ok, message = self.hook_answers.get(group, (True, f'{group} hooks done'))
            if ok and group in self.programs:
                self.program.run(self.now, self.programs[group])
            self.docking.on_hooks(decision.hooks.ticket, ok, message)
        command = decision.command
        if command is not None:
            self.commands.append((self.docking.state, command))
            if self.moves:
                self.pose = self.pose @ Pose2D(command.vx * DT, command.vy * DT, command.wz * DT)
        self.now += DT
        return decision

    def run(self, seconds: float, until=None):
        decision = None
        for _ in range(round(seconds / DT)):
            decision = self.tick()
            if until is not None and until(decision):
                break
        return decision

    def until_state(self, *states, seconds: float = 120.0):
        return self.run(seconds, lambda d: d.report.state in states)

    def states(self) -> list:
        out = []
        for d in self.decisions:
            if not out or out[-1] is not d.report.state:
                out.append(d.report.state)
        return out
