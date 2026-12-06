"""Who publishes commands: the AUTO source that drives, and the publishers of cmd_vel."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticArray

from dharma_control.core.arbiter import AUTO_SOURCES, NAV, Arbiter, Mode
from dharma_utils.ros import compat
from dharma_utils.ros.diagnostics import status as diagnostic

PERIOD_SEC = 1.0
PUBLISHERS = 'control_mux: cmd_vel publishers'


class SourceWatch:
    """Log AUTO source changes; report (log, diagnostics) other publishers on cmd_vel."""

    def __init__(self, node, log, arbiter: Arbiter, command_topic: str):
        self.node, self.log, self.arbiter = node, log, arbiter
        self.topic = compat.resolve_topic_name(node, command_topic)
        self.driving = NAV
        self.count = 1
        self.pub = node.create_publisher(DiagnosticArray, 'diagnostics', 10)

    def on_command(self, source: str):
        """Log which AUTO source drives, and commands of the other one while it does."""
        if self.arbiter.mode is not Mode.AUTO or source not in AUTO_SOURCES:
            return
        driving = self.arbiter.auto_source
        if driving != self.driving:
            self.driving = driving
            self.log.event('auto_source', source=driving)
        elif source != driving:
            self.log.warning(
                'AUTO command ignored: another source drives',
                source=source,
                driving=driving,
                throttle=2.0,
            )

    def check_publishers(self):
        """Count the publishers on cmd_vel; log a change and publish the diagnostics."""
        count = self.node.count_publishers(self.topic)
        if count != self.count:
            if count > 1:
                self.log.error('more than one publisher on cmd_vel', topic=self.topic,
                               publishers=count)  # fmt: skip
            else:
                self.log.info('the mux is the only publisher on cmd_vel', topic=self.topic)
            self.count = count
        level, message = ('error', 'another node publishes') if count > 1 else ('ok', 'mux only')
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.status = [diagnostic(PUBLISHERS, level, message, topic=self.topic, publishers=count)]
        self.pub.publish(msg)
