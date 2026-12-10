"""field.pivot_hold in the mux: the base pose in the odom frame (TF) and what the hold does."""

from __future__ import annotations

from dataclasses import asdict

from dharma_control.core.hold import HoldState, OdomPose

STALE_LOG_SEC = 5.0  # a turn without a fresh pose is warned at most this often


class HoldPose:
    """Look up odom <- base for the pivot hold (a TF listener only while it is on); log it."""

    def __init__(self, node, log, gate, field_config, frames):
        self.node, self.log, self.gate = node, log, gate
        self.odom, self.base = frames.odom, frames.base
        self._state = HoldState.OFF
        self._problem = ''  # why the last lookup gave no pose
        field_config.on_change(self._changed)
        if gate.holding:
            self._listen()

    def _listen(self):
        """Start the TF listener now, so its buffer holds poses before the first turn."""
        self.log.info('pivot hold on: odom pose from TF', odom=self.odom, base=self.base)
        _ = self.node.tf

    def _changed(self, old, new):
        was, now = asdict(old.pivot_hold), asdict(new.pivot_hold)
        changed = {n: v for n, v in now.items() if was[n] != v}
        if not changed:
            return
        self.log.warning('pivot hold changed', **changed, was=str({n: was[n] for n in changed}))
        if 'enabled' not in changed:
            return
        if now['enabled']:
            self._listen()
        else:
            self.node.release_tf()  # the mux reads no other TF

    def pose(self) -> OdomPose | None:
        """Return the newest base pose in the odom frame with its stamp (None: off or none)."""
        if not self.gate.holding:
            return None
        try:
            result = self.node.tf.lookup(self.odom, self.base)
        except Exception as error:  # an optional input: never the e-stop, a plain turn instead
            result, self.node.tf.error = None, repr(error)
        if result is None:
            self._problem = self.node.tf.error
            return None
        self._problem = f'{self.odom} <- {self.base} is {result.age:.2f} s old'
        p = result.pose2d
        return OdomPose(p.x, p.y, p.yaw, result.stamp)

    def report(self):
        """Log the hold's changes: giving up a turn, a turn without a fresh pose."""
        hold = self.gate.hold
        state = hold.state
        if state is HoldState.GAVE_UP and self._state is not HoldState.GAVE_UP:
            self.log.warning(
                'turn in place moved beyond field.pivot_hold.max_offset: no hold until it ends',
                offset=round(hold.offset, 3),
            )
        elif state is HoldState.STALE:
            self.log.warning(
                'no fresh odom pose: turning in place without the hold',
                reason=self._problem,
                throttle=STALE_LOG_SEC,
            )
        self._state = state
