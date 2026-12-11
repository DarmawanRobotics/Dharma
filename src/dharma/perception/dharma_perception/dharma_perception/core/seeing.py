"""The visibility model per cloud: live heads, odom grid memory, unseen ranges (pure)."""

from __future__ import annotations

import numpy as np

from dharma_perception.core.band import near_body
from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.grid import HEIGHT_TOL, VisibilityGrid
from dharma_perception.core.moving import MotionCells
from dharma_perception.core.sectors import SectorLayout
from dharma_perception.core.stage import Filtered
from dharma_perception.core.timeline import Timeline
from dharma_perception.core.unseen import UnseenRays
from dharma_perception.core.visibility import Head, Mask, VisibilityTable
from dharma_utils.robot import RobotProfile


class Seeing:
    """What the heads observe now and observed recently; obstacles kept while unseen."""

    def __init__(self, config: PerceptionConfig, robot: RobotProfile, layout: SectorLayout):
        v = config.visibility
        self.config = config
        self.robot = robot
        self.layout = layout
        self.table: VisibilityTable | None = None
        f = config.filter
        standing = max(f.height_min, f.near_height_min if f.floor_fit else 0.0) + HEIGHT_TOL
        self.grid = VisibilityGrid(
            v.grid_size, v.resolution, v.memory_sec, v.memory_distance, v.heights, standing,
            v.hold_sec, v.clear_sec, v.still_forget_sec,
        )  # fmt: skip
        if config.moving.enabled:
            motion = MotionCells(self.grid.n, v.resolution, config.moving, v.clear_sec)
            self.grid.motion = motion
        self.timeline = Timeline(robot, config.memory.max_jump)
        self.body = f.body(robot.footprint)  # the banded footprint and the parts: the robot
        self.parts = robot.body.parts()[:, :4] + f.body_margin * np.array([-1.0, 1.0, -1.0, 1.0])
        self.live: tuple[bool, ...] = ()
        self.warnings: list[str] = []
        band = near_body(self.body, self.parts, v.body_band) if v.body_band > 0.0 else None
        self.rays = UnseenRays(layout, self.on_robot, v.resolution, band)  # the robot never moves
        self._tables = 0  # tables built: what the rays cached as seen holds for one table
        self.kept_static = np.zeros(0, dtype=bool)  # per remembered point of the last step
        self._odom = None  # odom -> base of the cloud the grid holds; None: no grid now

    @property
    def ready(self) -> bool:
        """True once every head's mount is known."""
        return self.table is not None

    def set_heads(self, mounts: list[np.ndarray], masks: list[Mask | None]):
        """Build the static table from the base <- head transforms and their masks."""
        v = self.config.visibility
        heads = [Head.of_mount(m, v, mask) for m, mask in zip(mounts, masks)]  # same length
        self.table = VisibilityTable(heads, self.robot, self.layout.range_max + v.resolution)
        self._tables += 1
        self.warnings = self.table.warnings

    def on_robot(self, xy: np.ndarray) -> np.ndarray:
        """Return True for (N, 2) base xy on the banded footprint or a part (grown): the robot."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        on = self.body.contains(xy)
        for x0, x1, y0, y1 in self.parts:
            on |= (xy[:, 0] >= x0) & (xy[:, 0] <= x1) & (xy[:, 1] >= y0) & (xy[:, 1] <= y1)
        return on

    def clear(self):
        """Forget the grid (no odom pose, a jump or a gap longer than memory_sec)."""
        self.grid.clear()
        self.timeline.reset()

    @property
    def reach(self) -> float:
        """Return the range beyond which no point lies on the grid of the last step (m)."""
        return 0.0 if self._odom is None else self.grid.reach(self._odom)

    def static(self, xy: np.ndarray) -> np.ndarray:
        """Return True for (N, 2) base xy where an obstacle is static (as of the last step)."""
        if self._odom is None:  # no grid for this cloud: nothing is known static
            return np.zeros(len(xy), dtype=bool)
        return self.grid.static(xy, self._odom)

    def step(self, cloud: Filtered, confirmed: Obstacles) -> tuple[np.ndarray, np.ndarray]:
        """Return the remembered obstacles (base xy) and the unseen range per sector."""
        self.kept_static, self._odom = np.zeros(0, dtype=bool), None
        if self.table is None:
            return np.empty((0, 2)), self.layout.blocked()  # no head mount: the input is invalid
        v = self.config.visibility
        table = self.table
        if cloud.off_body is None:
            live = (True,) * len(table.heads)
        else:
            live = table.live(cloud.off_body, v.min_head_points)
        self.live = live

        def sees(xy):
            return table.sees(xy, live)

        def visible(xy):
            return table.visible(xy, live)

        odom = cloud.odom_base
        recent, reach = None, 0.0
        if odom is None:  # leveled by the IMU: no pose, nothing is remembered
            self.clear()
            remembered = np.empty((0, 2))
        else:
            last = self.timeline.stamp
            gap = v.memory_sec > 0.0 and last is not None and cloud.stamp - last > v.memory_sec
            stamp, jumped = self.timeline.advance(odom, cloud.stamp)
            if jumped or gap:  # a replay, an odom jump, or no good cloud for memory_sec
                self.grid.clear()
            # A cell on the robot or in its band is no observation (the filter drops what is
            # there): an obstacle the robot comes up to stays until its cell is seen off it.
            self.grid.update(odom, stamp, sees, confirmed.xy, confirmed.height, self.on_robot)
            remembered = self.grid.remembered(odom)
            off = ~self.robot.footprint.contains(remembered)  # on it: driven over
            remembered, self.kept_static = remembered[off], self.grid.remembered_static()[off]
            self._odom = odom

            def recent(xy):
                return self.grid.recent(xy, odom, stamp, v.seen_free_sec)

            reach = self.grid.reach(odom)

        # known free: a live head sees it now (cached per live heads), or saw it recently
        key = (self._tables, live)
        k = self.config.safety.k
        unseen = self.rays.ranges(visible, key, recent, reach, cloud.contact, k)
        return remembered, unseen
