"""NeuPAN as a Dharma path controller: route, pose and scan points in, (vx, vy, wz) out."""

# NeuPAN (Han et al., T-RO 2025, GPL-3.0, installed separately) solves a model predictive control
# problem with one collision constraint per obstacle point, the distances coming from a small
# network (DUNE) trained for the robot's body. Here it runs as an omni robot: it plans map-frame
# poses, this wrapper drives along them (between solves too), caps the speed along the route to
# the follower's and the part across it to the robot's max_vy, turns it into the body frame
# within the robot's limits and steers the heading along the route itself (NeuPAN's omni model
# keeps the heading, and has one speed limit in every direction).

from __future__ import annotations

import math
import os
import time

import numpy as np

from dharma_navigation.core.controllers.base import (
    CONTROLLERS,
    Command,
    PathController,
    TrackRequest,
)
from dharma_neupan.config import NeuPANConfig
from dharma_neupan.geometry import (
    body_distance,
    choose_lane,
    free_lanes,
    limit_route,
    limit_velocity,
    plan_at,
    reachable,
    route_frame,
    select_points,
    to_body,
    to_world,
)
from dharma_neupan.planner import build_planner, checkpoint_path, missing_libraries
from dharma_utils.math import wrap_angle

LANE_POINTS = 2000  # at most this many points (nearest) decide the lane
YIELD_SPEED = 0.15  # m/s backing straight away from someone at the body (yield)


@CONTROLLERS.register('neupan')
class NeuPANController(PathController):
    """Drive the route ahead around the scan points with NeuPAN (omni: vx, vy; wz along it)."""

    Config = NeuPANConfig
    strafes = True
    avoids = True

    @classmethod
    def unavailable(cls) -> str | None:
        """Return the missing libraries or packaged model, or None."""
        missing = missing_libraries()
        if missing:
            return f'missing Python packages: {", ".join(missing)} (see dharma_neupan README)'
        if not os.path.isfile(checkpoint_path('')):
            return f'no DUNE model {checkpoint_path("")}'
        return None

    def __init__(self, config=None, limits=None):
        super().__init__(config, limits)
        lim, cfg = self.limits, self.config
        if lim.max_vy <= 0.0:
            raise ValueError('neupan drives an omni robot: robot.kinematics must be omni')
        self.body = (lim.front, lim.rear, lim.half_width)
        self.avoids = cfg.own_avoidance  # the tracker reads it from the instance
        self.planner = build_planner(cfg, lim)
        self.clock, self.solved_at = 0.0, -math.inf
        self.world_velocity = (0.0, 0.0)
        self.lane = 0.0  # offset of the initial path beside the route (m, +left)
        self.status = {'solve_ms': None, 'min_distance': None, 'ok': True, 'lane': 0.0}
        self.solve_times: list[float] = []  # every solve (ms), for benchmarks

    def reset(self):
        """Forget the plan and the warm start (new route, restart)."""
        super().reset()
        self.planner.reset()
        self.solved_at = -math.inf
        self.world_velocity = (0.0, 0.0)
        self.lane = 0.0

    def compute(self, request: TrackRequest) -> Command:
        """Return the body velocity along NeuPAN's plan and the yaw rate toward the route."""
        cfg, pose = self.config, request.pose
        self.clock += max(request.dt, 0.0)
        route, s = request.route, request.s
        heading = route.chord_heading(s, min(s + cfg.heading_lookahead, route.length))
        error = self.heading_error = wrap_angle(heading - pose.yaw)  # turn.pivot_min_rate
        wz = self.clamp_wz(cfg.kp_yaw * error)
        if request.speed <= 0.0:  # held by the follower: no translation, the plan kept
            return Command(0.0, 0.0, wz)
        if self.clock - self.solved_at >= cfg.solve_period - 1e-6:
            self.solved_at = self.clock
            self.world_velocity = self.solve(request)
            planned = self.world_velocity
            if no_retreat(*planned, heading, cfg.max_reverse_speed) != planned:
                self.forward_start(heading)  # it planned to back off: start it forward again
        vxw, vyw = no_retreat(*self.track(pose), heading, cfg.max_reverse_speed)
        # the follower's speed holds along the route only, and the robot's max_vy across it on
        # its own: NeuPAN plans a swerve at up to hypot(max_vx, max_vy) in any direction, and
        # scaling the whole velocity into max_vy cut the forward part with it (0.62 to 0.38 m/s
        # in a 0.66 m/s swerve on the S10). The next solve starts from where the robot is
        lim = self.limits
        vxw, vyw = limit_route(vxw, vyw, heading, request.speed, lim.max_vy)
        vx, vy = to_body(vxw, vyw, pose.yaw)
        # and the robot's limits, direction kept (they bite with the body off the route heading)
        vx, vy = limit_velocity(vx, vy, lim.max_vx, lim.max_vy, math.inf)
        return Command(vx, vy, wz)

    def idle(self, seconds: float):
        """Not driven for seconds (a pause, a hold): its clock runs on, a long gap solves anew."""
        # a clock stood still would drive the plan from before the gap toward where the robot was
        self.clock += max(seconds, 0.0)

    def track(self, pose) -> tuple[float, float]:
        """Return the map-frame velocity that drives the last plan from where the robot is."""
        # the plan's own velocity at this moment, plus plan_gain per metre off the plan: between
        # solves (0.2 s on the S10) the robot is pulled back onto it, not left to drift
        plan = self.planned
        if not self.status['ok'] or plan is None or len(plan) < 2:
            return self.world_velocity  # none: zero after a failed solve
        cfg = self.config
        velocity, position = plan_at(plan, cfg.step_time, self.clock - self.solved_at)
        error = position - (pose.x, pose.y)
        return tuple(float(v) for v in velocity + cfg.plan_gain * error)

    def forward_start(self, heading: float):
        """Make NeuPAN's next solve start from standing, facing along the route (warm start)."""
        plan = getattr(self.planner, 'cur_vel_array', None)
        if plan is not None:
            plan[0, :] = 0.0
            plan[1, :] = heading

    def choose_lane(self, request, world, stations, xy, yaw) -> float:
        """Return the offset of the initial path: the route, or a lane beside it that is free."""
        cfg, lim = self.config, self.limits
        along, lateral = route_frame(world, stations, xy, yaw)
        s = request.s
        near = (along >= s - lim.rear - cfg.lane_margin) & (along <= s + cfg.lane_lookahead)
        free = free_lanes(lateral[near], lim.half_width, cfg.lane_margin, cfg.max_lane_offset)
        here = request.route.lateral(request.pose, s) - request.offset
        # beside the body now: a lane behind a wall or another obstacle is out of reach
        m = cfg.lane_margin
        side = (along >= s - lim.rear - m) & (along <= s + lim.front + m)
        free = reachable(free, here, lateral[side], lim.half_width, 0.0)
        lane = choose_lane(free, self.lane, here)
        return self.lane if lane is None else lane  # no lane: NeuPAN holds on the last one

    def solve(self, request: TrackRequest) -> tuple[float, float]:
        """Run NeuPAN once; return the map-frame velocity, zero when it holds or fails."""
        cfg, pose = self.config, request.pose
        points = np.asarray(request.obstacles, dtype=float).reshape(-1, 2)
        if not cfg.unseen and len(request.unseen):  # the points without data come last
            points = points[: len(points) - len(request.unseen)]
        near = select_points(points, cfg.range_m, cfg.voxel_m, cfg.dune_max_num, self.body)
        distance = float(body_distance(near[:1], *self.body)[0]) if len(near) else None
        world = to_world(near, pose.x, pose.y, pose.yaw).T if len(near) else None
        state = np.array([[pose.x], [pose.y], [pose.yaw]])
        start = time.perf_counter()
        try:
            stations, xy, yaw = route_samples(request, cfg)
            if cfg.max_lane_offset > 0.0:  # every point in range, not only DUNE's nearest
                every = select_points(points, cfg.range_m, cfg.voxel_m, LANE_POINTS, self.body)
                every = to_world(every, pose.x, pose.y, pose.yaw)
                self.lane = self.choose_lane(request, every, stations, xy, yaw)
            self.planner.set_initial_path(initial_path(stations, xy, yaw, self.lane, request.s))
            self.planner.set_reference_speed(float(request.speed))
            action, info = self.planner.forward(state, world)
            vx, vy = float(action[0, 0]), float(action[1, 0])
            plan = [np.asarray(p).reshape(-1)[:2] for p in info.get('opt_state_list', [])]
            ok = math.isfinite(vx) and math.isfinite(vy) and not info.get('stop', False)
            if info.get('stop', False) and len(near):  # within collision_threshold: yield
                vx, vy = yield_velocity(near[0], pose.yaw, cfg.max_reverse_speed)
                plan, ok = [], cfg.max_reverse_speed > 0.0
        except Exception:  # a failed solve holds the robot; the status says so
            vx = vy = 0.0
            plan, ok = [], False
        ms = (time.perf_counter() - start) * 1000.0
        self.solve_times.append(ms)
        if ms > cfg.max_solve_ms:  # its plan is already old: hold
            ok = False
        if not ok:
            vx = vy = 0.0
        self.planned = np.array(plan, dtype=float) if plan else None
        self.status = {
            'solve_ms': round(ms, 1),
            'min_distance': None if distance is None else round(distance, 3),
            'ok': ok,
            'lane': round(float(self.lane), 3),  # m, +left: its initial path beside the route
        }
        return vx, vy


def yield_velocity(nearest, yaw: float, max_reverse: float) -> tuple[float, float]:
    """Return the map-frame velocity straight away from the nearest robot-frame point."""
    # NeuPAN stops within collision_threshold of a point: someone who stepped up to the body.
    # Backing off at YIELD_SPEED (at most max_reverse_speed; 0: hold) makes room for them; the
    # guard and the mux field check the move like any other
    x, y = float(nearest[0]), float(nearest[1])
    norm = math.hypot(x, y)
    speed = min(YIELD_SPEED, max_reverse)
    if norm < 1e-6 or speed <= 0.0:
        return 0.0, 0.0
    bx, by = -x / norm * speed, -y / norm * speed  # robot frame, away from the point
    c, s = math.cos(yaw), math.sin(yaw)
    return c * bx - s * by, s * bx + c * by


def route_samples(request: TrackRequest, cfg: NeuPANConfig):
    """Return stations, (offset) points and headings of the route from behind the body ahead."""
    route, s = request.route, request.s
    lo = max(0.0, s - 1.0)  # behind: the lane check covers the rear of the body
    hi = min(route.length, s + max(cfg.path_window, cfg.lane_lookahead))
    stations = np.unique(np.append(np.arange(lo, hi, cfg.path_spacing), hi))
    if len(stations) < 2:
        stations = np.array([max(0.0, hi - cfg.path_spacing), hi])
    xy = np.array([route.shifted_point(t, request.offset) for t in stations])
    step = np.diff(xy, axis=0)
    yaw = np.arctan2(step[:, 1], step[:, 0])
    yaw = np.append(yaw, yaw[-1])
    still = np.hypot(step[:, 0], step[:, 1]) < 1e-9  # repeated points: the next heading
    yaw[:-1][still] = yaw[1:][still]
    return stations, xy, yaw


def no_retreat(vx: float, vy: float, heading: float, max_reverse: float) -> tuple[float, float]:
    """Return a map-frame velocity whose part backward along heading is at most max_reverse."""
    # NeuPAN backs away from obstacles it cannot pass (its clearance reward); the follower's
    # detour and backtrack decide about going back, so it may only ease off a little.
    c, s = math.cos(heading), math.sin(heading)
    along = vx * c + vy * s
    if along >= -max_reverse:
        return vx, vy
    cut = along + max_reverse  # negative: the part beyond the allowed backing
    return vx - cut * c, vy - cut * s


def initial_path(stations, xy, yaw, lane: float, s: float | None = None) -> list:
    """Return NeuPAN's initial path [x, y, theta, gear] from s on, lane metres to the left."""
    first = 0 if s is None else int(np.searchsorted(stations, s - 1e-9))
    first = min(first, len(stations) - 2)
    c, n = np.cos(yaw), np.sin(yaw)
    x, y = xy[:, 0] - lane * n, xy[:, 1] + lane * c
    return [np.array([[x[i]], [y[i]], [yaw[i]], [1.0]]) for i in range(first, len(stations))]
