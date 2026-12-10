"""The status topics the state reports, kept as the newest plain snapshot of each."""

from __future__ import annotations

import time

from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from dharma_bridge.core.controller import controller_view
from dharma_bridge.core.state import Snapshot
from dharma_bridge.utils import convert
from dharma_bridge.utils.body_height import BodyHeight
from dharma_bridge.utils.side_camera import SideCameraStatus
from dharma_interfaces.msg import (
    ControlStatus,
    HealthStatus,
    LocalizationStatus,
    NavigationStatus,
    TripStatus,
)
from dharma_utils.ros import COMMAND, LATCHED, SENSOR

STALE_CONTROL = 'control status stale'


class Inputs:
    """Subscribe to the stack's status topics and keep their newest values."""

    def __init__(self, node, drive, frames, charge_topic: str = '', config=None):
        self._node, self._drive, self._frames = node, drive, frames
        self.control = self.nav = self.localization = self.health = None
        self.battery = self.trip = self.cmd = None
        self.charge = ''  # the driver's charge_state; '' when not read
        self.controller = None  # navigation/controller: the path controllers; None: not heard
        guard = node.guarded
        sub = node.create_subscription
        sub(ControlStatus, 'control/status', node.locked(self._on_control), LATCHED)
        sub(NavigationStatus, 'navigation/status', guard(self._on_nav), LATCHED)
        sub(LocalizationStatus, 'localization/status', guard(self._on_localization), LATCHED)
        sub(HealthStatus, 'health/status', guard(self._on_health), LATCHED)
        sub(TripStatus, 'odometry/trip', guard(self._on_trip), LATCHED)
        sub(BatteryState, 'battery', guard(self._on_battery), SENSOR)
        sub(Twist, 'cmd_vel', guard(self._on_cmd), COMMAND)
        sub(String, 'navigation/controller', guard(self._on_controller), LATCHED)
        if charge_topic:
            sub(String, charge_topic, node.locked(self._on_charge), LATCHED)
        height = config.telemetry.body_height_topic if config else ''
        status = config.side_camera.status_topic if config else ''
        self.body_height, self.side_camera = (
            BodyHeight(node, height),
            SideCameraStatus(node, status),
        )

    def _on_control(self, msg: ControlStatus):
        self.control = convert.control_view(msg)
        self._drive.on_status(convert.control(msg, time.monotonic()))

    def _on_nav(self, msg: NavigationStatus):
        self.nav = convert.nav_view(msg)

    def _on_localization(self, msg: LocalizationStatus):
        self.localization = convert.localization_view(msg)

    def _on_health(self, msg: HealthStatus):
        self.health = convert.health_view(msg)

    def _on_trip(self, msg: TripStatus):
        self.trip = convert.trip(msg)

    def _on_battery(self, msg: BatteryState):
        self.battery = convert.battery(msg)

    def _on_cmd(self, msg: Twist):
        self.cmd = convert.twist(msg)

    def _on_controller(self, msg: String):
        view = controller_view(msg.data)
        if view is not None:  # a broken message keeps the last good one
            self.controller = view

    def _on_charge(self, msg: String):
        self.charge = msg.data
        self._drive.on_charge(msg.data)

    def pose(self) -> tuple | None:
        """Return (x, y, yaw) of the base in the map frame, or None."""
        result = self._node.tf.lookup(self._frames.map, self._frames.base)
        if result is None:
            return None
        pose = result.pose2d
        return (pose.x, pose.y, pose.yaw)

    def tf_age(self, frame: str) -> float | None:
        """Return the age in s of the newest transform base <- frame (a tag), None without one."""
        result = self._node.tf.lookup(self._frames.base, frame)
        return None if result is None else float(result.age)

    def map_pose(self, max_age: float):
        """Return (the base's Pose2D in the map frame, '') or (None, why) when not fresh."""
        tf = self._node.tf
        result = tf.fresh(self._frames.map, self._frames.base, max_age)
        if result is None:
            return None, tf.error or 'no transform'
        return result.pose2d, ''

    def snapshot(self, seq: int, source: str, **extra) -> Snapshot:
        """Return everything the next state reports."""
        now = time.monotonic()
        stale = self.control is not None and not self._drive.status_fresh(now)
        return Snapshot(
            seq=seq,
            source=source,
            control=self.control,
            nav=self.nav,
            localization=self.localization,
            pose=self.pose(),
            battery=self.battery,
            cmd=self.cmd,
            health=self.health,
            trip=self.trip,
            issues=(STALE_CONTROL,) if stale else (),
            control_stale=stale,
            charge=self.charge,
            controller=self.controller,
            body_height=self.body_height.view(now),
            side_camera=self.side_camera.view(now),
            **extra,
        )
