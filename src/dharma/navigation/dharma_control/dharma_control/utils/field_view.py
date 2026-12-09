"""control/field_view: the protective field's zones and blockers for an operator's screen."""

from __future__ import annotations

import json
import time

from std_msgs.msg import String

from dharma_control.core.arbiter import Mode
from dharma_control.core.command import ZERO
from dharma_control.core.zones import field_view
from dharma_utils.ros import COMMAND

TOPIC = 'control/field_view'
PERIOD_SEC = 0.5  # 2 Hz: for a screen, not for safety
COMPACT = (',', ':')


class FieldView:
    """Publish the field view at 2 Hz, only while something subscribes (the bridge for an app)."""

    def __init__(self, node, gate, arbiter, mux, field_now):
        self._node, self._gate, self._arb, self._mux = node, gate, arbiter, mux
        self._field_now = field_now  # mono -> (FieldState, clearance, scale), as control/status
        self._pub = node.create_publisher(String, TOPIC, COMMAND)
        # no on_error: a failure here is logged, it never engages the e-stop of the robot
        node.every(PERIOD_SEC, self.publish, steady=True)

    def publish(self):
        """Publish the view of the newest command (a standing robot without one)."""
        if self._pub.get_subscription_count() == 0:
            return
        mono = time.monotonic()
        state = self._field_now(mono)[0]
        cmd, remote = self._command(mono)
        view = self._gate.view(mono, self._node.now_sec())
        payload = field_view(self._gate.field, cmd, view, remote, state)
        self._pub.publish(String(data=json.dumps(payload, separators=COMPACT)))

    def _command(self, mono: float) -> tuple:
        """Return (the newest gated command, REMOTE) while it is fresh, else ZERO in the mode."""
        last = self._gate.last
        remote = self._arb.mode is Mode.REMOTE
        if last is None:
            return ZERO, remote
        cmd, was_remote, at = last
        timeout = self._mux.remote_timeout_sec if was_remote else self._mux.nav_timeout_sec
        if was_remote != remote or mono - at > timeout:
            return ZERO, remote
        return cmd, remote
