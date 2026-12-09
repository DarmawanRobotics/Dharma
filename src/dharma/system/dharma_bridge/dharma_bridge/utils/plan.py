"""The controller plan stream (M_NP_NA_1): the poses the path controller drives next."""

from __future__ import annotations

import math
import time

from nav_msgs.msg import Path

from dharma_bridge.core.controller import plan_payload
from dharma_bridge.core.streams import next_due
from dharma_bridge.core.types import TypeId

PLAN_HZ = 10.0  # at most this many plan frames a second; an empty one (clear) always goes


class PlanStream:
    """Forward navigation/controller_plan to the live session; an empty path clears the line."""

    def __init__(self, node, send, map_frame: str):
        self._node, self._send, self._map = node, send, map_frame
        self._due = -math.inf
        node.create_subscription(Path, 'navigation/controller_plan', node.guarded(self.on_plan), 5)

    def on_plan(self, msg: Path):
        """Send the plan when the rate allows one, an empty one at once."""
        now = time.monotonic()
        frame = msg.header.frame_id
        if msg.poses and frame and frame != self._map:
            self._node.log.warning(
                'controller plan not in the map frame, not sent', frame=frame, throttle=10.0
            )
            return
        if msg.poses and now < self._due:
            return
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if self._send(TypeId.M_NP_NA_1, plan_payload(points)) and points:
            self._due = next_due(self._due, now, 1.0 / PLAN_HZ)
