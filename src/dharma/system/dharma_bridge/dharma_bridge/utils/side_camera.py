"""The side-camera node for the app: its status in the state, its obstacles as a layer."""

from __future__ import annotations

import math
import time

from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from dharma_bridge.core.lidar import Cloud, CloudError
from dharma_bridge.core.side_camera import (
    LAYER,
    LAYER_HZ,
    WAITING_SEC,
    StatusKeeper,
    layer_payload,
)
from dharma_bridge.core.streams import next_due
from dharma_bridge.core.types import TypeId
from dharma_utils.ros import SENSOR_LATEST, compat


class SideCameraStatus:
    """Subscribe the node's status with side_camera.status_topic set: the state's side_camera."""

    def __init__(self, node, topic: str):
        self._keeper = StatusKeeper(time.monotonic())
        self.topic = topic
        if topic:
            node.create_subscription(String, topic, node.guarded(self._on_status), SENSOR_LATEST)

    def _on_status(self, msg: String):
        self._keeper.take(msg.data, time.monotonic())

    def view(self, now: float) -> dict | None:
        """Return side_camera for the next state, or None: the state leaves it out."""
        return self._keeper.view(now) if self.topic else None


class SideCameraLayer:
    """The node's obstacles as the side_camera layer: subscribed while wanted, LAYER_HZ at most."""

    def __init__(self, node, topic: str, base: str, send):
        self._node, self._base, self._send = node, base, send  # send(kind, payload) -> bool
        self.topic = compat.resolve_topic_name(node, topic) if topic else ''
        self._sub, self._wanted = None, False
        self._due = self._sent = -math.inf

    @property
    def offered(self) -> list:
        """Return ['side_camera'] with an obstacles topic, else nothing."""
        return [LAYER] if self.topic else []

    def follow(self, wanted: bool):
        """Subscribe or unsubscribe for the live session's wants."""
        node = self._node
        self._wanted = bool(wanted and self.topic)
        if self._wanted and self._sub is None:
            callback = node.guarded(self._on_cloud)
            self._sub = node.create_subscription(PointCloud2, self.topic, callback, SENSOR_LATEST)
            self._due = -math.inf
        elif not self._wanted and self._sub is not None:
            node.destroy_subscription(self._sub)
            self._sub = None

    def state(self, now: float) -> dict:
        """Return state.layers' side_camera: off, ok or waiting; nothing without the topic."""
        if not self.topic:
            return {}
        word = 'off'
        if self._wanted:
            word = 'ok' if now - self._sent <= WAITING_SEC else 'waiting'
        return {LAYER: {'state': word}}

    def _on_cloud(self, msg: PointCloud2):
        """Send the newest obstacles as a layer frame when LAYER_HZ allows one."""
        now = time.monotonic()
        if now < self._due:
            return
        frame = msg.header.frame_id or self._base
        if frame != self._base:
            self._node.log.warning(
                'side camera obstacles not in the base frame, not sent', frame=frame, throttle=5.0
            )
            return
        fields = {f.name: (f.offset, f.datatype) for f in msg.fields}
        cloud = Cloud(msg.data, msg.width, msg.height, msg.point_step, msg.row_step, fields,
                      bool(msg.is_bigendian))  # fmt: skip
        try:
            payload = layer_payload(cloud)
        except CloudError as error:
            self._node.log.warning(
                'side camera obstacles not read', reason=str(error), throttle=5.0
            )
            return
        if self._send(TypeId.M_FV_NA_1, payload):
            self._due, self._sent = next_due(self._due, now, 1.0 / LAYER_HZ), now
