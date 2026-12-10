"""The known-free rule in the mux: safety_unseen in, its state on diagnostics and in the log."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticArray

from dharma_control.utils.convert import to_scan
from dharma_interfaces.msg import SectorScan
from dharma_utils.ros import SENSOR_LATEST
from dharma_utils.ros.diagnostics import status as diagnostic
from dharma_utils.safety.known_free import TOPIC

PERIOD_SEC = 1.0
NAME = 'control_mux: known-free rule'
ACTIVE = 'active: commands keep to space observed now or seen free lately'


class KnownFree:
    """Feed perception/safety_unseen to the gate; WARN (never ERROR) while it is inactive."""

    def __init__(self, node, log, gate, on_error):
        self.node, self.log, self.gate = node, log, gate
        self.pub = node.create_publisher(DiagnosticArray, 'diagnostics', 10)
        node.create_subscription(SectorScan, TOPIC, self._on_unseen, SENSOR_LATEST)
        node.every(PERIOD_SEC, self.report, steady=True, on_error=on_error)
        self._reported = None

    def _on_unseen(self, msg: SectorScan):
        s = to_scan(msg)
        args = (s.angle_min, s.angle_increment, s.ranges, s.range_max)
        problem = self.gate.unseen.update(s.frame_id, s.stamp_sec, *args)
        if problem:
            self.log.warning(f'{TOPIC} rejected', reason=problem, throttle=2.0)

    def report(self):
        """Publish the state; log each change of it (the problem itself at most every 5 s)."""
        problem = self.gate.unseen.problem
        if problem:
            self.log.warning('known-free rule inactive', reason=problem, throttle=5.0)
        elif self._reported:
            self.log.info('known-free rule active')
        self._reported = problem
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        level, text = ('warn', f'inactive: {problem}') if problem else ('ok', ACTIVE)
        msg.status = [diagnostic(NAME, level, text)]
        self.pub.publish(msg)
