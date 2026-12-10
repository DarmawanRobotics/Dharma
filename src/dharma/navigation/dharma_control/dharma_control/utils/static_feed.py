"""Static obstacles in the mux: safety_moving in, its state on diagnostics and in the log."""

from __future__ import annotations

import time

from diagnostic_msgs.msg import DiagnosticArray

from dharma_control.utils.convert import to_scan
from dharma_interfaces.msg import SectorScan
from dharma_utils.ros import SENSOR_LATEST
from dharma_utils.ros.diagnostics import status as diagnostic

TOPIC = 'perception/safety_moving'
PERIOD_SEC = 1.0
NAME = 'control_mux: static obstacles'
ACTIVE = 'active: obstacles perception knows static get the static sizes, no person allowance'
INACTIVE = f'no fresh {TOPIC} with the safety scan: every obstacle counts as moving'


class StaticFeed:
    """Feed perception/safety_moving to the gate (field.static_enabled); WARN while unused."""

    def __init__(self, node, log, gate, config, on_error):
        self.node, self.log, self.gate = node, log, gate
        self._active = None
        if not config.static_enabled:
            return
        self.pub = node.create_publisher(DiagnosticArray, 'diagnostics', 10)
        node.create_subscription(SectorScan, TOPIC, self._on_moving, SENSOR_LATEST)
        node.every(PERIOD_SEC, self.report, steady=True, on_error=on_error)

    def _on_moving(self, msg: SectorScan):
        problem = self.gate.update_moving(to_scan(msg), time.monotonic())
        if problem:
            self.log.warning(f'{TOPIC} not used', reason=problem, throttle=2.0)

    def active(self, mono: float) -> bool:
        """Return True when a scan was split by its safety_moving within the last period."""
        at = self.gate.scan.paired_at
        return at is not None and mono - at <= PERIOD_SEC

    def report(self):
        """Publish the state; log each change of it (a mismatch at most every 5 s)."""
        active, problem = self.active(time.monotonic()), self.gate.scan.moving_problem
        if problem:
            self.log.warning(f'{TOPIC} not used', reason=problem, throttle=5.0)
        if active != self._active:
            log = self.log.info if active else self.log.warning
            log('static obstacles', state=ACTIVE if active else INACTIVE)
        self._active = active
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        level, text = ('ok', ACTIVE) if active else ('warn', problem or INACTIVE)
        msg.status = [diagnostic(NAME, level, text)]
        self.pub.publish(msg)
