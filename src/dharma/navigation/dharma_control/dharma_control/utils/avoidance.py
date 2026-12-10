"""Changes of the field while running: field.in_remote (reported while off) and its sizes."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticArray

from dharma_utils.ros.diagnostics import status as diagnostic

PERIOD_SEC = 1.0
AVOIDANCE = 'control_mux: remote obstacle avoidance'
OFF = 'off: REMOTE ignores the safety scan; e-stop, speed limits and AUTO unchanged'
ON = 'on: the protective field limits REMOTE too'
SIZES = ('margin', 'remote_margin', 'lateral_margin', 'yaw_margin')  # changeable while running
LOGGED = (*SIZES, 'static_margin', 'static_lateral_margin')  # each change logged


class RemoteAvoidance:
    """Apply changes of field.in_remote to the gate, log each and report it on diagnostics."""

    def __init__(self, node, log, field_config, gate, on_error):
        self.node, self.log, self.gate = node, log, gate
        self.pub = node.create_publisher(DiagnosticArray, 'diagnostics', 10)
        field_config.on_change(self._changed)
        node.every(PERIOD_SEC, self.report, steady=True, on_error=on_error)
        if not field_config.value.in_remote:
            self.log.warning('REMOTE obstacle avoidance is off', parameter='field.in_remote')
        self._warn_raised()
        self.report()

    def _warn_raised(self):
        """Warn about sizes below field.min_gap: the field uses the floor instead."""
        for name, (given, used) in self.gate.field.raised.items():
            self.log.warning(
                'field size below field.min_gap, raised', size=name, given=given, used=used
            )

    def _changed(self, old, new):
        self.gate.field.config = new
        self._warn_raised()
        sizes = {n: getattr(new, n) for n in LOGGED if getattr(old, n) != getattr(new, n)}
        if sizes:
            was = {n: getattr(old, n) for n in sizes}
            self.log.warning('protective field size changed', **sizes, was=str(was))
        if old.in_remote == new.in_remote:
            return
        word = 'on' if new.in_remote else 'off'
        self.log.warning(f'REMOTE obstacle avoidance switched {word}', parameter='field.in_remote')
        self.report()

    def report(self):
        """Publish the state: WARN while off, OK while on."""
        on = self.gate.field.config.in_remote
        msg = DiagnosticArray()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.status = [diagnostic(AVOIDANCE, 'ok' if on else 'warn', ON if on else OFF)]
        self.pub.publish(msg)
