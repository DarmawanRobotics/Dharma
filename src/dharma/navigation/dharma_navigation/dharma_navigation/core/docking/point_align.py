"""ALIGNING: silence, a turn in place to the charging point's heading, silence, then charge."""

from __future__ import annotations

import math

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.docking.point_inputs import PointInputs
from dharma_navigation.core.docking.state import D
from dharma_utils.math import Pose2D, wrap_angle


class AlignPhase:
    """Mixin of PointDocking: docking turns the robot itself (control/dock_cmd_vel)."""

    def _align(self, now: float):
        """Start aligning: settle first, so that the mux hands the robot over to docking."""
        self._go(D.ALIGNING, 'aligning: settling', now)
        self._step('settle_in', now)
        self.align_clock.reset()
        self.stall.reset()

    def _aligning(self, inputs: PointInputs, dt: float) -> Command | None:
        """Run one tick of ALIGNING; return the command (None: publish nothing)."""
        why = self._align_abort(inputs, dt)
        if why:
            self._fail(why)
            return None
        pose = inputs.pose.pose
        error = wrap_angle(pose.yaw - self.point.yaw)
        if self.step != 'turn' and not self._settled(inputs, error):
            return None
        if not inputs.armed:
            self.paused = ('disarmed',)
            return Command()  # neutral commands arm docking in the mux
        return self._turn(pose, error, inputs.now, dt)

    def _align_abort(self, inputs: PointInputs, dt: float) -> str:
        """Return why aligning fails now, or ''; run its clock (frozen while disarmed)."""
        cp = self.cp
        if inputs.estop or inputs.remote:
            return 'e-stop engaged' if inputs.estop else 'operator took over (REMOTE)'
        why = self._pose_why(inputs)
        if why:
            return why
        held = self.step == 'turn' and not inputs.armed
        self.paused = ('disarmed',) if held else ()
        if self.align_clock.run(dt, paused=held) > cp.align_timeout_sec:
            return f'aligning took longer than {cp.align_timeout_sec:.0f} s'
        return ''

    def _settled(self, inputs: PointInputs, error: float) -> bool:
        """Settle in silence; then charge when aligned (False) or start turning (True)."""
        if inputs.now - self.step_since < self.cp.settle_sec:
            return False
        if abs(error) <= math.radians(self.cp.yaw_tolerance_deg):
            self._ready(inputs.now)
            return False
        self._step('turn', inputs.now)
        self.stall.reset()
        return True

    def _turn(self, pose: Pose2D, error: float, now: float, dt: float) -> Command | None:
        """Turn toward the heading; within half the tolerance one zero, then settle again."""
        if abs(error) <= 0.5 * math.radians(self.cp.yaw_tolerance_deg):
            self._step('settle_out', now)
            self.message = 'aligning: settling'
            return Command()
        command = Command(0.0, 0.0, self._yaw_rate(error))
        if self.stall.stalled(pose, command, dt):
            self._fail('held: commanded to turn but not turning (control field?)')
            return None
        self.message = f'aligning: {math.degrees(abs(error)):.0f} deg to turn'
        return command

    def _yaw_rate(self, error: float) -> float:
        """Return the turn rate for a heading error (robot - point), floored, capped."""
        cp = self.cp
        cap = min(cp.max_yaw_rate, self.limits.max_wz)
        rate = min(max(cp.kp_yaw * abs(error), cp.min_yaw_rate), cap)
        return -math.copysign(rate, error)

    def _ready(self, now: float):
        """Aligned: start the robot's charging program, or dock here without one."""
        if self._has('start_charge'):
            self._go(D.PROGRAM, 'starting the charging program', now)
            self._request('start_charge')
            self.step_since = now
        else:
            self.step = ''
            self._go(D.DOCKED, 'at the charging point', now)
