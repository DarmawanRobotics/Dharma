"""The known-free rule in the follower: safety_unseen in, its state on diagnostics and the log."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticArray

from dharma_interfaces.msg import SectorScan
from dharma_utils.ros.diagnostics import status as diagnostic
from dharma_utils.ros.qos import SENSOR_LATEST
from dharma_utils.ros.time import to_sec
from dharma_utils.safety import UnseenFeed, UnseenSpace
from dharma_utils.safety.known_free import TOPIC

PERIOD_SEC = 1.0
NAME = 'path_follower: known-free rule'
ACTIVE = 'active: motions keep to space observed now or seen free lately'


class UnseenInput:
    """Keep safety_unseen for the safety scan (known_free.enabled); WARN, never ERROR."""

    def __init__(self, node, group, config, robot):
        self.node, self.feed = node, UnseenFeed(robot.footprint, robot.frames.base, config)
        self.scan_stamp = 0.0  # of the newest safety scan
        if not config.enabled:
            return
        self.pub = node.create_publisher(DiagnosticArray, 'diagnostics', 10)
        node.create_subscription(
            SectorScan, TOPIC, self.on_unseen, SENSOR_LATEST, callback_group=group
        )
        node.every(PERIOD_SEC, self.report, steady=True)

    def on_scan(self, msg: SectorScan):
        """Note the stamp of a safety scan: safety_unseen must be about as new."""
        self.scan_stamp = to_sec(msg.header.stamp)

    def on_unseen(self, msg: SectorScan):
        """Keep a safety_unseen scan."""
        args = (msg.angle_min, msg.angle_increment, msg.ranges, msg.range_max)
        problem = self.feed.update(msg.header.frame_id, to_sec(msg.header.stamp), *args)
        if problem:
            self.node.get_logger().warning(
                f'{TOPIC} rejected: {problem}', throttle_duration_sec=2.0
            )

    def space(self) -> UnseenSpace | None:
        """Return the unseen space for the newest safety scan (None: rule off or inactive)."""
        return self.feed.space(self.scan_stamp)

    def report(self):
        """Publish the state; WARN (throttled log too) while the rule is inactive."""
        problem = self.feed.problem
        if problem:
            self.node.get_logger().warning(
                f'known-free rule inactive: {problem}', throttle_duration_sec=5.0
            )
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        level, text = ('warn', f'inactive: {problem}') if problem else ('ok', ACTIVE)
        msg.status = [diagnostic(NAME, level, text)]
        self.pub.publish(msg)
