"""dock_patrol: off the dock, the loaded route, back onto the dock (its rules and phases)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_bridge.core.charge import charge_refusal, charge_task
from dharma_bridge.core.routes import NO_SITE
from dharma_bridge.core.sites import (
    CHANGING,
    DOCKING,
    DOCKING_STATES,
    MAPPING,
    ROUTE,
    ROUTE_RUNNING,
)

PHASES = (
    'undocking',  # docking/undock, then standing off the dock settle_sec (the driver lets go)
    'starting',  # waiting for AUTO, localization, a fresh control/status; the route is started
    'patrolling',  # the route runs (nav_pause, nav_resume as always)
    'returning',  # the route is done: docking goes to the charging point
    'docking',  # docking aligns, then the robot's own charging program docks it
    'docked',  # the end: on the dock
    'failed',  # the end: the message says why; the robot stays where it is
    'cancelled',  # the end: nav_stop or dock_cancel; the robot stays where it is
)
RUNNING = frozenset(PHASES[:5])
UNDOCK, START, DOCK = 'undock', 'start', 'dock'  # the calls of the sequence
STOP, CANCEL = 'stop', 'cancel'  # the calls that halt a step: navigation/stop, docking/cancel
OWN = (UNDOCK, START, DOCK)
HALT = {'patrolling': STOP, 'returning': CANCEL, 'docking': CANCEL}  # the step under way, ended
UNDO = {START: STOP, DOCK: CANCEL}  # a call that succeeds after the end
WHAT = {UNDOCK: 'undocking', START: 'starting the route', DOCK: 'docking'}
FOLLOW = {'going': 'returning', 'aligning': 'docking', 'program': 'docking'}  # docking -> phase
BUSY = DOCKING_STATES - {'docked'}  # a docking under way: going, aligning, program, undocking
NO_DOCKING = 'no docking status: docking_node does not run'
ESTOP = 'e-stop engaged: release it first'
REMOTE = 'REMOTE mode: switch to AUTO first'
NO_POINT = 'the active site has no charging point: mark_dock sets it'
NOT_LOCALIZED = 'not localized: the route and the charging point are map poses'
NO_ROUTE = 'no route loaded: load_route first'
BATTERY = 'the battery is critical: let it charge first'  # navigation pauses for it
ENGAGED = 'e-stop engaged'  # how an e-stop ends a dock patrol


@dataclass(frozen=True)
class Facts:
    """What dock_patrol checks before it starts, in words ('' not known or none)."""

    docking: str  # the docking/status word; '' stale or not heard
    charge: str  # the driver's charge_state
    estop: bool
    remote: bool  # REMOTE mode, any source
    site: str  # the active site
    has_point: bool  # the active site has a charging point
    mapping: bool
    localized: bool
    loaded: bool  # navigation/waypoints gave the bridge a route
    nav: str  # the navigation/status state name
    holds: tuple  # its pause reasons (operator, estop, remote, localization, battery, ...)
    other_route: str  # why nav_start would be refused for the site ('' it would not)
    changing: bool  # a site change of this bridge runs


@dataclass(frozen=True)
class Seen:
    """What one step of a dock patrol reads ('' not known)."""

    docking: str = ''  # the docking/status word; '' stale or not heard
    docking_message: str = ''
    charge: str = ''  # the driver's charge_state
    nav: str = ''  # the navigation/status state name
    nav_message: str = ''
    estop: bool = False
    wait: str = ''  # why the route cannot start now ('' it can)


@dataclass(frozen=True)
class PatrolView:
    """state.dock_patrol: the phase, what it waits for or why it ended, the route file."""

    phase: str
    message: str
    route: str


def on_dock(docking: str, charge: str) -> bool:
    """Return True while the robot rests on the dock: docked, or charge_state charging."""
    return docking == 'docked' or charge == 'charging'


def refusal(facts: Facts) -> str | None:
    """Return why dock_patrol cannot start now (the first rule that matches), or None."""
    f = facts
    tasked = charge_task(f.charge) and not on_dock(f.docking, f.charge)  # docking, leaving
    rules = (
        (not f.docking, NO_DOCKING),
        (f.estop, ESTOP),
        (f.remote, REMOTE),
        (not f.site, NO_SITE),
        (not f.has_point, NO_POINT),
        (f.mapping, MAPPING.format(f.site)),
        (not f.localized, NOT_LOCALIZED),
        (f.docking in BUSY, DOCKING),
        (tasked, charge_refusal(f.charge)),
        (not f.loaded, NO_ROUTE),
        (f.nav in ROUTE_RUNNING, ROUTE),
        ('battery' in f.holds, BATTERY),
        (bool(f.other_route), f.other_route),
        (f.changing, CHANGING),
    )
    return next((why for hit, why in rules if hit), None)


def wait_reason(control: str, remote: bool, localized: bool, charge: str) -> str:
    """Return why the route waits to start ('' it can); control: why control/status is old."""
    if control:
        return control
    if remote:
        return 'REMOTE mode'
    if not localized:
        return 'not localized'
    return charge_refusal(charge) or ''


class DockPatrol:
    """One dock patrol: its phase, stepped by tick; the calls it asks for come from take()."""

    def __init__(self, settle_sec: float, wait_sec: float, route: str, rests: bool, now: float):
        self.settle_sec, self.wait_sec, self.route = settle_sec, wait_sec, route
        self.phase = self.message = ''
        self.answer: tuple | None = None  # (ok, message) of the command, once known
        self.calling = ''  # the call in flight ('' none)
        self._out: list = []  # the calls to make now
        self._since = now  # when this phase began, or showed progress last
        self._off: float | None = None  # undocking: off the dock since
        self._seen = False  # this phase's own work (the route, docking) was seen running
        if rests:
            self._go('undocking', 'leaving the dock', now)
            self._call(UNDOCK)
        else:
            self._go('starting', 'starting the route', now)
            self._call(START)

    @property
    def running(self) -> bool:
        """True until docked, failed or cancelled."""
        return self.phase in RUNNING

    def view(self) -> PatrolView:
        """Return the state of this dock patrol."""
        return PatrolView(self.phase, self.message, self.route)

    def take(self) -> list:
        """Return the calls to make now, each once."""
        out, self._out = self._out, []
        return out

    def estop(self):
        """End on an e-stop: the route is stopped; docking_node ends its own driving on it."""
        self.end('failed', ENGAGED, own=CANCEL)

    def end(self, phase: str, message: str, own: str = ''):
        """End now (failed, cancelled); halt the step under way unless own (the ender's call)."""
        if not self.running:
            return
        halt = HALT.get(self.phase, '')
        if halt and halt != own and not self.calling:  # a call in flight is undone when answered
            self._out.append(halt)
        self._end(phase, message)

    def called(self, ok: bool, message: str, now: float):
        """Take the answer of the call in flight; after the end, undo what it started."""
        call, self.calling = self.calling, ''
        if not self.running:
            if ok and call in UNDO:
                self._out.append(UNDO[call])
        elif not ok:
            self._end('failed', f'{WHAT.get(call, call)} failed: {message}')
        elif call == UNDOCK:
            self._since = now
            self._answer(True, 'dock patrol started: leaving the dock')
        elif call == START:
            self._go('patrolling', 'the route runs, then docking', now)
            self._answer(True, 'dock patrol started: the route runs, then docking')
        else:
            self._since, self.message = now, message or self.message

    def tick(self, seen: Seen, now: float):
        """Take one step on what the stack reports now."""
        if not self.running:
            return
        if seen.estop:
            self.estop()
        elif not self.calling:
            STEPS[self.phase](self, seen, now)

    # the phases ---------------------------------------------------------------------------

    def _undocking(self, seen: Seen, now: float):
        word = seen.docking
        if word == 'undocking':  # docking_node times the robot's own leaving
            self._seen, self._since, self._off = True, now, None
            self.message = seen.docking_message or 'leaving the dock'
            return
        if word == 'failed' and self._seen:
            self._end('failed', f'undocking failed: {seen.docking_message or word}')
            return
        if word != 'idle' or charge_task(seen.charge):
            self._off = None
        elif self._off is None:
            self._off, self.message = now, 'off the dock: waiting for the robot to settle'
        if self._off is not None and now - self._off >= self.settle_sec:
            self._go('starting', 'starting the route', now)
        elif self._off is None and now - self._since > self.wait_sec:
            where = f'docking {word or "unknown"}, charge_state {seen.charge or "unknown"}'
            self._end('failed', f'the robot did not leave the dock: {where}')

    def _starting(self, seen: Seen, now: float):
        if seen.docking in FOLLOW:  # docking started meanwhile (dock_start): followed
            self._follow(seen, now)
        elif not seen.wait:
            self.message = 'starting the route'
            self._call(START)
        elif now - self._since > self.wait_sec:
            self._end('failed', f'the route cannot start: {seen.wait}')
        else:
            self.message = f'waiting to start the route: {seen.wait}'

    def _patrolling(self, seen: Seen, now: float):
        nav = seen.nav
        if seen.docking in FOLLOW:  # docking started meanwhile (dock_start): followed
            self._follow(seen, now)
        elif nav in ROUTE_RUNNING:
            self._seen = True
        elif not self._seen:  # navigation/status may still tell of the run before
            if now - self._since > self.wait_sec:
                why = seen.nav_message or nav or 'no navigation status'
                self._end('failed', f'the route did not start: {why}')
        elif nav == 'GOAL_REACHED':
            self._go('returning', 'route done: going back to the dock', now)
            self._call(DOCK)
        elif nav == 'INACTIVE':
            self._end('cancelled', f'the route was stopped: {seen.nav_message or nav}')
        else:  # OFF_PATH, FAILED
            self._end('failed', f'the route ended {nav}: {seen.nav_message or nav}')

    def _returning(self, seen: Seen, now: float):
        word = seen.docking
        if word == 'docked':
            self._end('docked', seen.docking_message or 'docked')
        elif word in FOLLOW:
            self._follow(seen, now)
        elif self._seen and word:  # failed; idle (docking/cancel), undocking (dock_stop)
            why = seen.docking_message or word
            self._end('failed' if word == 'failed' else 'cancelled', f'docking ended: {why}')
        elif now - self._since > self.wait_sec:
            why = 'no docking status' if not word else seen.docking_message or word
            self._end('failed', f'docking did not go on: {why}')

    # helpers ------------------------------------------------------------------------------

    def _follow(self, seen: Seen, now: float):
        self.phase, self._seen, self._since = FOLLOW[seen.docking], True, now
        self.message = seen.docking_message or self.message

    def _go(self, phase: str, message: str, now: float):
        self.phase, self.message, self._since = phase, message, now
        self._seen, self._off = False, None

    def _call(self, call: str):
        self.calling = call
        self._out.append(call)

    def _answer(self, ok: bool, message: str):
        if self.answer is None:
            self.answer = (ok, message)

    def _end(self, phase: str, message: str):
        self.phase, self.message = phase, message
        self._answer(phase == 'docked', message)


STEPS = {'undocking': DockPatrol._undocking, 'starting': DockPatrol._starting,
         'patrolling': DockPatrol._patrolling, 'returning': DockPatrol._returning,
         'docking': DockPatrol._returning}  # fmt: skip


def patrol_fields(view: PatrolView) -> dict:
    """Return the state.dock_patrol object."""
    return {'phase': view.phase, 'message': view.message, 'route': view.route}
