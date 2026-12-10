"""The driver's body height for the state: telemetry.body_height_topic, std_msgs/Float32 [m]."""

from __future__ import annotations

from std_msgs.msg import Float32

from dharma_bridge.core.body_height import HeightKeeper
from dharma_utils.ros import SENSOR_LATEST


class BodyHeight:
    """Subscribe the body height when its topic is set; the state's body_height."""

    def __init__(self, node, topic: str):
        self._keeper = HeightKeeper()
        self.topic = topic
        if topic:
            node.create_subscription(Float32, topic, node.guarded(self._on_height), SENSOR_LATEST)

    def _on_height(self, msg: Float32):
        self._keeper.take(msg.data)

    def view(self, now: float) -> float | None:
        """Return body_height for the next state, or None: the state leaves it out."""
        return self._keeper.view(now)
