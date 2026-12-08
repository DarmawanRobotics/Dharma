"""PROGRAM, DOCKED, UNDOCKING at the charging point: the robot's own program runs, Dharma waits."""

from __future__ import annotations

from dharma_navigation.core.controllers.base import Command
from dharma_navigation.core.docking.point_base import ADOPTED
from dharma_navigation.core.docking.point_inputs import IDLE_WORD, PointInputs
from dharma_navigation.core.docking.state import D

WAIT = "waiting for the robot's charging program"
WAITING = {
    'docking': 'the robot docks (its own program)',
    'error': 'the robot reports a charging error: waiting',
}
ON_DOCK = {
    'charging': 'docked: charging',
    'error': 'docked: the robot reports error (on the dock without current?)',
    IDLE_WORD: 'docked: the robot reports idle',
}


class ChargePhases:
    """Mixin of PointDocking: nothing is commanded here except the optional back-off."""

    def _on_dock(self, inputs: PointInputs, dt: float) -> Command | None:
        """Run one tick of PROGRAM, DOCKED or UNDOCKING."""
        if self.state is D.PROGRAM:
            self._program(inputs)
        elif self.state is D.DOCKED:
            self._docked(inputs)
        elif self.step == 'reverse':
            return self._reverse(inputs, dt)
        else:
            self._undocking(inputs)
        return None

    # ------------------------------------------------------------------ PROGRAM

    def _program(self, inputs: PointInputs):
        cp, now, word = self.cp, inputs.now, inputs.word
        if self.step == 'start_charge':
            if not self._answered('starting the charging program'):
                return
            if cp.program_timeout_sec <= 0.0:
                self._docked_now('docked (charging not confirmed: program_timeout_sec 0)', now)
                return
            self._step('wait', now)
            self.moved_on, self.error_since = False, None
        if self.step != 'wait':
            return
        if word == 'charging' or inputs.charging:
            self._docked_now('docked: charging', now)
        elif word == 'undocking':
            self._go(D.UNDOCKING, 'leaving the dock', now)
            self._undock_wait(now)
        else:
            self._program_wait(inputs)

    def _program_wait(self, inputs: PointInputs):
        """Wait for charging; fail on an error, an early end, a start that never comes."""
        cp, word = self.cp, inputs.word
        waited = inputs.now - self.step_since
        self.moved_on = self.moved_on or word not in (None, IDLE_WORD)
        if self._error_too_long(word, inputs.now):
            self._fail('the robot reports a charging error')
        elif word == IDLE_WORD and self.moved_on:
            self._fail('the charging program ended without charging')
        elif word == IDLE_WORD and waited > cp.program_start_sec:
            self._fail('the robot did not start its charging program (charge_state idle)')
        elif waited > cp.program_timeout_sec:
            self._fail(
                f'no charging reported within {cp.program_timeout_sec:.0f} s'
                f' (charge_state {word or "unknown"})'
            )
        elif self.outside and word == 'docking':
            self.message = ADOPTED
        else:
            self.message = WAITING.get(word, WAIT)

    def _error_too_long(self, word: str | None, now: float) -> bool:
        """Return True once the robot reported error for error_timeout_sec."""
        if word != 'error':
            self.error_since = None
            return False
        if self.error_since is None:
            self.error_since = now
        return now - self.error_since >= self.cp.error_timeout_sec

    # ------------------------------------------------------------------ DOCKED

    def _docked_now(self, message: str, now: float):
        self.step = ''
        self._go(D.DOCKED, message, now)

    def _docked(self, inputs: PointInputs):
        """Stay docked until the robot leaves on its own or docking/undock; say what it reports."""
        word = inputs.word
        if word == 'undocking':
            self._go(D.UNDOCKING, 'leaving the dock', inputs.now)
            self._undock_wait(inputs.now)
            return
        message = ON_DOCK.get(word, f'docked: the robot reports {word}')
        if word is None:
            message = 'docked: charging' if inputs.charging else self.message
        if message != self.message:
            self.message = message
            self.notes.append(message)

    # ------------------------------------------------------------------ UNDOCKING

    def _undock_wait(self, now: float):
        """Wait for the robot's program to leave the dock (the stop_charge hooks answered)."""
        self._step('leave', now)
        self.moved_on, self.error_since = False, None
        self.message = 'leaving the dock'

    def _undocking(self, inputs: PointInputs):
        cp, now, word = self.cp, inputs.now, inputs.word
        if self.step == 'stop_charge':
            if self._answered('stopping the charge'):
                self._undock_wait(now)
            return
        if self.step != 'leave':
            return
        self.moved_on = self.moved_on or word not in (None, IDLE_WORD)
        if self._error_too_long(word, now):
            self._fail('the robot reports a charging error')
        elif self._left(inputs):
            self._leave(now)
        elif now - self.step_since > cp.undock_timeout_sec:
            self._fail(
                f'the robot did not report leaving the dock within {cp.undock_timeout_sec:.0f} s'
                f' (charge_state {word or "unknown"})'
            )
        elif word is not None:
            self.message = f"the robot's program leaves the dock (charge_state {word})"
        else:
            self.message = 'leaving the dock: waiting for the battery to stop charging'

    def _left(self, inputs: PointInputs) -> bool:
        """Return True once the robot reports that it left the dock (or cannot report it)."""
        word = inputs.word
        if word is not None:
            settled = inputs.now - self.step_since >= self.cp.settle_sec
            return word == IDLE_WORD and (self.moved_on or settled)
        return inputs.charging is None or not inputs.charging

    def _leave(self, now: float):
        """Back away undock_distance when asked, else undocked where the robot stands."""
        if self.cp.undock_distance <= 0.0:
            self.step = ''
            self._go(D.IDLE, 'undocked', now)
            return
        self._step('reverse', now)
        self.anchor = None
        self.clock.reset()
        self.stall.reset()
        self.message = 'backing away from the charging point'

    def _reverse(self, inputs: PointInputs, dt: float) -> Command | None:
        """Back straight away (backward) at undock.speed until undock_distance or its timeout."""
        undock = self.config.undock
        if inputs.estop or inputs.remote:
            self._fail('e-stop engaged' if inputs.estop else 'operator took over (REMOTE)')
            return None
        pose = self._fresh_pose(inputs)
        if pose is None:
            self._fail(self._pose_why(inputs))
            return None
        held = not inputs.armed
        self.paused = ('disarmed',) if held else ()
        if held:
            return Command()
        if self.anchor is None:
            self.anchor = pose
        far = self.anchor.distance(pose) >= self.cp.undock_distance
        if far or self.clock.run(dt) > undock.timeout_sec:
            self.zero_once, self.step = True, ''
            self._go(D.IDLE, 'undocked', inputs.now)
            return None
        command = Command(-min(undock.speed, self.limits.max_vx), 0.0, 0.0)
        if self.stall.stalled(pose, command, dt):
            self._fail('held: commanded to back away but not moving (control field?)')
            return None
        return command
