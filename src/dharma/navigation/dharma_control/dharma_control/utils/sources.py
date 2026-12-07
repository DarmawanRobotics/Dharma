"""Who publishes commands: the AUTO source that drives, and the publishers of cmd_vel."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticArray

from dharma_control.core.arbiter import AUTO_SOURCES, NAV, Arbiter, Mode
from dharma_utils.ros.diagnostics import status as diagnostic

PERIOD_SEC = 1.0
PUBLISHERS = 'control_mux: cmd_vel publishers'


class SourceWatch:
    """Log AUTO source changes; report (log, diagnostics) other publishers on cmd_vel."""

    def __init__(self, node, log, arbiter: Arbiter, command_pub):
        self.node, self.log, self.arbiter = node, log, arbiter
        self.topic = command_pub.topic_name  # remapped, on Foxy too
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
        level, message = report(count)
        if count != self.count:
            if level == 'error':
                self.log.error(message, topic=self.topic, publishers=count)
            else:
                self.log.info(message, topic=self.topic)
            self.count = count
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.status = [diagnostic(PUBLISHERS, level, message, topic=self.topic, publishers=count)]
        self.pub.publish(msg)


def report(count: int) -> tuple[str, str]:
    """Return the diagnostic level and message for a count of cmd_vel publishers."""
    if count < 1:
        return 'error', 'the mux cannot see its own publisher on cmd_vel'
    if count > 1:
        return 'error', 'more than one publisher on cmd_vel'
    return 'ok', 'the mux is the only publisher on cmd_vel'
