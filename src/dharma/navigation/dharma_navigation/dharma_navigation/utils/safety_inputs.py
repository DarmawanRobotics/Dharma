"""The follower's safety inputs: the safety scan, the avoidance output and safety_unseen."""

from __future__ import annotations

from functools import partial

from dharma_interfaces.msg import AvoidanceCommand, SectorScan
from dharma_navigation.core.follower.state import ScanInput
from dharma_navigation.utils import conversions as conv
from dharma_navigation.utils.known_free import UnseenInput
from dharma_utils.ros import COMMAND, SENSOR_LATEST
from dharma_utils.ros.time import monotonic


class SafetyInputs:
    """Keep the newest safety scan, avoidance output and unseen space for the control tick."""

    def __init__(self, node, group, config, robot):
        self.node, self.robot = node, robot
        self.scan, self.avoidance = None, None  # (value(s), monotonic time received)
        sub = partial(node.create_subscription, callback_group=group)
        sub(SectorScan, 'perception/safety_scan', self.on_scan, SENSOR_LATEST)
        sub(AvoidanceCommand, 'navigation/avoidance', self.on_avoidance, COMMAND)
        self.unseen = UnseenInput(node, group, config.known_free, robot)

    def on_scan(self, msg: SectorScan):
        """Keep the safety scan; a sector without data is an obstacle, none with data blocks."""
        robot, reach = self.robot, self.node.follower.guard.reach()
        view, blocked = conv.scan_view(msg, robot.footprint, reach, robot.frames.base)
        self.scan = (view, blocked, monotonic())
        self.unseen.on_scan(msg)

    def on_avoidance(self, msg: AvoidanceCommand):
        """Keep the latest avoidance output."""
        self.avoidance = (conv.avoidance_out(msg), monotonic())

    def read(self, now: float) -> tuple:
        """Return (ScanInput or None, avoidance output or None, its age in s) at monotonic now."""
        scan, avoidance, age = None, None, float('inf')
        if self.scan is not None:
            view, blocked, at = self.scan
            scan = ScanInput.of(view, blocked, now - at, self.unseen.space())
        if self.avoidance is not None:
            avoidance, at = self.avoidance
            age = now - at
        return scan, avoidance, age
