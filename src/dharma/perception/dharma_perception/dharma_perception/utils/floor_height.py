"""The robot's reported height above the floor, for a robot that stands at more than one."""

from __future__ import annotations

import math
import time

from std_msgs.msg import Float32

from dharma_utils.ros import SENSOR_LATEST


class FloorHeight:
    """filter.floor_height_topic's newest height (base_link above the floor), checked."""

    def __init__(self, node, config, base_height: float):
        self.node, self.config, self.base_height = node, config, base_height
        self._got: tuple[float, float] | None = None  # (m, monotonic receipt)
        self._used: float | None = None  # the height the last cloud used; None: base_height
        if config.floor_height_topic:
            node.create_subscription(
                Float32, config.floor_height_topic, self.on_height, SENSOR_LATEST
            )

    def on_height(self, msg: Float32):
        """Keep the newest reported height."""
        self._got = (float(msg.data), time.monotonic())

    def now(self) -> float | None:
        """Return the reported height to use, None for robot.base_height (logged once a while)."""
        c, got = self.config, self._got
        if not c.floor_height_topic:
            return None
        why = ''
        if got is None:
            why = f'nothing on {c.floor_height_topic}'
        elif not (math.isfinite(got[0]) and c.floor_height_min <= got[0] <= c.floor_height_max):
            why = f'reported {got[0]:.3f} m, outside {c.floor_height_min}-{c.floor_height_max}'
        elif time.monotonic() - got[1] > c.floor_height_timeout:
            why = f'the last height is {time.monotonic() - got[1]:.1f} s old'
        if why:
            self.node.log.warning(
                'floor at robot.base_height', base_height=self.base_height, reason=why,
                throttle=10.0,
            )  # fmt: skip
            self._used = None
            return None
        if self._used is None or abs(got[0] - self._used) > 0.02:
            self.node.log.info(
                'floor from the reported height', height=round(got[0], 3),
                base_height=self.base_height, topic=c.floor_height_topic,
            )  # fmt: skip
            self._used = got[0]
        return got[0]
