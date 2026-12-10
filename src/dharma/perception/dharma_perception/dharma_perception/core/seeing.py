"""The visibility model per cloud: live heads, odom grid memory, unseen ranges (pure)."""

from __future__ import annotations

import numpy as np

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.grid import VisibilityGrid
from dharma_perception.core.sectors import SectorLayout
from dharma_perception.core.stage import Filtered
from dharma_perception.core.timeline import Timeline
from dharma_perception.core.unseen import unseen_ranges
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
        self.grid = VisibilityGrid(v.grid_size, v.resolution, v.memory_sec, v.memory_distance)
        self.timeline = Timeline(robot, config.memory.max_jump)
        self.body = config.filter.body(robot.reach)  # samples inside are the robot
        self.live: tuple[bool, ...] = ()

    @property
    def ready(self) -> bool:
        """True once every head's mount is known."""
        return self.table is not None

    def set_heads(self, mounts: list[np.ndarray], masks: list[Mask | None]):
        """Build the static table from the base <- head transforms and their masks."""
        v = self.config.visibility
        heads = [Head.of_mount(m, v, mask) for m, mask in zip(mounts, masks)]  # same length
        self.table = VisibilityTable(heads, self.robot, self.layout.range_max + v.resolution)

    def clear(self):
        """Forget the grid (blind or blocked clouds)."""
        self.grid.clear()
        self.timeline.reset()

    def step(self, cloud: Filtered, confirmed: Obstacles) -> tuple[np.ndarray, np.ndarray]:
        """Return the remembered obstacles (base xy) and the unseen range per sector."""
        if self.table is None:
            return np.empty((0, 2)), self.layout.blocked()  # no head mount: the input is invalid
        v = self.config.visibility
        table = self.table
        if cloud.off_body is None:
            live = (True,) * len(table.heads)
        else:
            live = table.live(cloud.off_body, v.min_head_points)
        self.live = live

        def visible(xy):
            return table.visible(xy, live)

        odom = cloud.odom_base
        if odom is None:  # leveled by the IMU: no pose, nothing is remembered
            self.clear()
            remembered, known_free = np.empty((0, 2)), visible
        else:
            stamp, jumped = self.timeline.advance(odom, cloud.stamp)
            if jumped:
                self.grid.clear()
            self.grid.update(odom, stamp, visible, confirmed.xy)
            remembered = self.grid.remembered(odom)

            def known_free(xy):
                return visible(xy) | self.grid.recent(xy, odom, stamp, v.seen_free_sec)

        k = self.config.safety.k
        unseen = unseen_ranges(self.layout, known_free, self.body, v.resolution, cloud.contact, k)
        return remembered, unseen
