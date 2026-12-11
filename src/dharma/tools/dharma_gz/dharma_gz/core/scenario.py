"""People of a trial and the judge's clearance (pure): where each one is at a time, how close."""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

# The S10's hull around base_link (footprint with the wheels and the LiDAR guard tips), CCW
HULL = np.array([[0.53, -0.07], [0.53, 0.07], [0.42, 0.23], [-0.42, 0.23],
                 [-0.53, 0.07], [-0.53, -0.07], [-0.42, -0.23], [0.42, -0.23]])  # fmt: skip
PARKED = (-30.0, -20.0)  # out of the building
RADIUS = {'person': 0.19, 'child': 0.14, 'foot': 0.08}


def kind(name: str) -> str:
    """Return the kind of a people model (person, child, foot)."""
    return name.split('_', maxsplit=1)[0]


def hull_distance(robot: tuple[float, float, float], point: tuple[float, float]) -> float:
    """Return the distance (m) from a point to the robot's hull (negative: inside)."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = point[0] - x, point[1] - y
    px, py = c * dx + s * dy, -s * dx + c * dy  # into base_link
    edges = np.roll(HULL, -1, axis=0) - HULL
    rel = np.array([px, py]) - HULL
    t = np.clip(np.einsum('ij,ij->i', rel, edges) / np.einsum('ij,ij->i', edges, edges), 0.0, 1.0)
    nearest = HULL + t[:, None] * edges
    d = float(np.min(np.hypot(*(np.array([px, py]) - nearest).T)))
    inside = bool(np.all(edges[:, 0] * rel[:, 1] - edges[:, 1] * rel[:, 0] >= 0.0))
    return -d if inside else d


@dataclass
class Walker:
    """One model on waypoints (x, y, wait s) at a walking speed, from a trigger on (else parked).

    Its clock starts start s after the robot first passes trigger_x (world x; None: at once),
    so a person steps in where the robot is whenever it gets there. loop: back to the first
    waypoint and on; else it stays at the last one.
    """

    name: str
    points: list = field(default_factory=list)
    speed: float = 1.0
    start: float = 0.0
    trigger_x: float | None = None
    loop: bool = False

    def pose(self, t: float) -> tuple[float, float]:
        """Return where the model is t s after its clock started (negative: parked)."""
        pts = self.points
        if not pts or t < self.start:
            return PARKED
        if len(pts) == 1:
            return pts[0][0], pts[0][1]
        legs = []
        n = len(pts) if self.loop else len(pts) - 1
        for i in range(n):
            x, y, wait = pts[i]
            nx, ny, _ = pts[(i + 1) % len(pts)]
            legs.append((x, y, nx, ny, wait, math.hypot(nx - x, ny - y) / max(self.speed, 1e-3)))
        total = sum(wait + walk for *_, wait, walk in legs)
        u = t - self.start
        if self.loop:
            u %= total
        elif u >= total:
            return pts[-1][0], pts[-1][1]
        for x, y, nx, ny, wait, walk in legs:
            if u < wait:
                return x, y
            u -= wait
            if u < walk:
                f = u / walk
                return x + f * (nx - x), y + f * (ny - y)
            u -= walk
        return pts[-1][0], pts[-1][1]


# Trials on the mall world (aisle |y| < 4 along x; the aisle route runs y = 0 from x -15 to 15,
# the robot starts at x -16 facing +x; the planters leave a 1.0 m gap at x 5)
SCENARIOS = {
    'empty': [],
    # someone steps in front of the robot and stands at its nose 15 s, then leaves
    'nose': [
        Walker(
            'person_0',
            [(-8.6, 1.6, 0.0), (-8.6, 0.0, 15.0), (-8.6, 3.2, 0.0)],
            1.2,
            trigger_x=-11.0,
        )
    ],
    # a child stands on the route, a person beside it; both stay
    'standing': [Walker('child_0', [(-6.0, 0.05, 0.0)]), Walker('person_0', [(-5.4, 0.7, 0.0)])],
    # someone walks the route toward the robot, another a little beside it
    'oncoming': [
        Walker('person_0', [(4.0, 0.0, 0.0), (-17.0, 0.0, 0.0)], 1.0, trigger_x=-14.0),
        Walker('person_1', [(8.0, 0.7, 0.0), (-17.0, 0.7, 0.0)], 0.8, 3.0, -14.0),
    ],
    # people cross the aisle just ahead of the robot
    'crossing': [
        Walker('person_0', [(-7.0, -3.5, 0.0), (-7.0, 3.5, 0.0)], 1.2, trigger_x=-10.5),
        Walker('person_1', [(-1.0, 3.5, 0.0), (-1.0, -3.5, 0.0)], 1.0, trigger_x=-4.0),
    ],
    # two people stand in the 1.0 m gap between the planters 20 s, then walk on
    'blocked': [
        Walker('person_0', [(5.0, 0.0, 20.0), (9.0, 0.0, 0.0)], 1.0, trigger_x=1.5),
        Walker('person_1', [(5.6, 0.2, 20.0), (9.0, 0.6, 0.0)], 1.0, trigger_x=1.5),
    ],
    # someone follows the robot closely from behind, and a foot near the route
    'follow': [
        Walker('person_0', [(-15.5, 0.0, 0.0), (8.0, 0.0, 0.0)], 0.45, 0.0, -14.0),
        Walker('foot_0', [(-3.0, 0.35, 0.0)]),
    ],
    # five people walking about the aisle at once
    'mixed': [
        Walker('person_0', [(-12, -3, 0.5), (0, 2.5, 1.0), (10, -2, 0.5)], 1.1, loop=True),
        Walker('person_1', [(12, 3, 1.0), (-4, -2.5, 0.0), (-14, 2, 2.0)], 0.9, 2.0, loop=True),
        Walker('person_2', [(-2, 3.5, 0.0), (-2, -3.5, 0.0)], 1.3, 1.0, loop=True),
        Walker('person_3', [(6, -3.5, 1.0), (6, 3.5, 1.0)], 0.7, 3.0, loop=True),
        Walker('child_0', [(-10, 1.0, 2.0), (-7, -1.0, 2.0)], 0.9, loop=True),
    ],
}
