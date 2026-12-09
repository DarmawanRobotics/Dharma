"""Obstacle points for NeuPAN and the robot body: no NeuPAN, numpy only."""

from __future__ import annotations

import math

import numpy as np


def body_vertices(front: float, rear: float, half_width: float) -> np.ndarray:
    """Return the body rectangle around base_link as (2, 4) vertices, counter-clockwise."""
    return np.array(
        [[-rear, front, front, -rear], [-half_width, -half_width, half_width, half_width]],
        dtype=float,
    )


def body_distance(points: np.ndarray, front: float, rear: float, half_width: float) -> np.ndarray:
    """Return the distance of robot-frame points to the body rectangle (0 inside)."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    cx, hx = (front - rear) / 2.0, (front + rear) / 2.0
    dx = np.maximum(np.abs(points[:, 0] - cx) - hx, 0.0)
    dy = np.maximum(np.abs(points[:, 1]) - half_width, 0.0)
    return np.hypot(dx, dy)


def select_points(
    points: np.ndarray,
    range_m: float,
    voxel_m: float,
    max_points: int,
    body: tuple[float, float, float],
) -> np.ndarray:
    """Return robot-frame points within range_m of the body, one per voxel, the nearest first."""
    # Points inside the body are the robot itself and left out; at most max_points are kept, the
    # nearest to the body (NeuPAN would otherwise thin them evenly, the near ones too).
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    points = points[np.all(np.isfinite(points), axis=1)]
    if not len(points):
        return np.zeros((0, 2))
    distance = body_distance(points, *body)
    keep = (distance > 0.0) & (distance <= range_m)
    points, distance = points[keep], distance[keep]
    if voxel_m > 0.0 and len(points):
        cells = np.floor(points / voxel_m).astype(np.int64)
        order = np.argsort(distance, kind='stable')  # the nearest point of each cell stays
        _, first = np.unique(cells[order], axis=0, return_index=True)
        chosen = order[first]
        points, distance = points[chosen], distance[chosen]
    order = np.argsort(distance, kind='stable')[:max_points]
    return points[order]


def to_world(points: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    """Return robot-frame (N, 2) points in the map frame as (N, 2)."""
    c, s = math.cos(yaw), math.sin(yaw)
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


def to_body(vx: float, vy: float, yaw: float) -> tuple[float, float]:
    """Return a map-frame velocity in the robot frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy


def limit_velocity(
    vx: float, vy: float, max_vx: float, max_vy: float, max_speed: float
) -> tuple[float, float]:
    """Scale a robot-frame velocity, direction kept, into |vx| <= max_vx, |vy| <= max_vy, speed."""
    scale = 1.0
    if abs(vx) > max_vx:
        scale = min(scale, max_vx / abs(vx))
    if abs(vy) > max_vy:
        scale = min(scale, max_vy / abs(vy))
    speed = math.hypot(vx, vy)
    if speed > max_speed:
        scale = min(scale, max_speed / speed)
    return vx * scale, vy * scale


def limit_route(
    vx: float, vy: float, heading: float, max_along: float, max_across: float
) -> tuple[float, float]:
    """Cap a map-frame velocity to max_along along heading, then its part across to max_across."""
    # faster along than allowed: scaled, direction kept (the same path, slower); across: capped
    # on its own, the part along kept (a swerve the robot cannot strafe does not slow it down)
    c, s = math.cos(heading), math.sin(heading)
    along, across = vx * c + vy * s, -vx * s + vy * c
    if along > max_along:
        scale = max(max_along, 0.0) / along
        along, across = along * scale, across * scale
    across = max(-max_across, min(max_across, across))
    return along * c - across * s, along * s + across * c


def plan_at(plan: np.ndarray, step: float, t: float) -> tuple[np.ndarray, np.ndarray]:
    """Return the velocity and the position at time t of (N, 2) poses step seconds apart."""
    plan = np.asarray(plan, dtype=float).reshape(-1, 2)
    k = min(max(int(t / step), 0), len(plan) - 2)  # past the end: on with its last step
    velocity = (plan[k + 1] - plan[k]) / step
    return velocity, plan[k] + velocity * (t - k * step)


def route_frame(points: np.ndarray, stations: np.ndarray, xy: np.ndarray, yaw: np.ndarray):
    """Return (along, lateral) of map points against a sampled route (stations, xy, yaw)."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(points):
        return np.zeros(0), np.zeros(0)
    d = points[:, None, :] - xy[None, :, :]
    k = np.argmin((d * d).sum(axis=2), axis=1)
    rel = points - xy[k]
    c, s = np.cos(yaw[k]), np.sin(yaw[k])
    return stations[k] + rel[:, 0] * c + rel[:, 1] * s, -rel[:, 0] * s + rel[:, 1] * c


def free_lanes(lateral: np.ndarray, half_width: float, margin: float, max_offset: float,
               step: float = 0.05) -> np.ndarray:  # fmt: skip
    """Return the lateral offsets (m, +left) where the body passes every point by margin."""
    offsets = np.arange(-max_offset, max_offset + step / 2.0, step)
    offsets = np.round(offsets / step) * step
    if not len(lateral):
        return offsets
    gap = np.abs(lateral[None, :] - offsets[:, None]).min(axis=1)
    return offsets[gap >= half_width + margin]


def reachable(lanes: np.ndarray, here: float, beside: np.ndarray, half_width: float,
              margin: float) -> np.ndarray:  # fmt: skip
    """Return the lanes the body slides to from here without crossing a point beside it."""
    lo = np.minimum(lanes, here) - half_width - margin
    hi = np.maximum(lanes, here) + half_width + margin
    if not len(beside):
        return lanes
    crossed = (beside[None, :] > lo[:, None]) & (beside[None, :] < hi[:, None])
    return lanes[~crossed.any(axis=1)]


def choose_lane(free: np.ndarray, previous: float, here: float) -> float | None:
    """Return the route itself when free, else the previous lane, else the free one nearest."""
    if not len(free):
        return None
    for want in (0.0, previous):
        if np.any(np.isclose(free, want, atol=1e-6)):
            return want
    return float(free[np.argmin(np.abs(free - here))])
