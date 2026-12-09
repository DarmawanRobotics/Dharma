"""dock_patrol of the handheld: off the dock, the loaded route, back onto the dock."""

from __future__ import annotations

import os

from std_srvs.srv import Trigger

from dharma_bridge.core.charge import charge_task
from dharma_bridge.core.patrol import (
    CANCEL,
    DOCK,
    OWN,
    START,
    STOP,
    UNDOCK,
    DockPatrol,
    Facts,
    PatrolView,
    Seen,
    on_dock,
    refusal,
    wait_reason,
)
from dharma_bridge.core.routes import remembered_route
from dharma_bridge.core.sites import PATROL
from dharma_bridge.utils.clients import Chain, Clients, Step
from dharma_interfaces.srv import SetPath

NAME = 'dock_patrol'  # offered with docking_node, like the docking commands
SERVICES = {UNDOCK: 'docking/undock', DOCK: 'docking/dock', STOP: 'navigation/stop',
            CANCEL: 'docking/cancel'}  # fmt: skip
ENDERS = {'nav_stop': STOP, 'dock_cancel': CANCEL}  # they end a dock patrol; the call they make


class DockPatrols:
    """dock_patrol: one dock patrol at a time, stepped by Commands.tick (no session needed)."""

    def __init__(self, node, commands, inputs, drive, config):
        self._node, self._commands, self._inputs, self._drive = node, commands, inputs, drive
        self._cfg, self._remember_file = config.docking, config.commands.loaded_route_file
        self._timeout = config.commands.call_timeout_sec
        self._clients = Clients(node)
        self.patrol: DockPatrol | None = None  # the last dock patrol; None before the first
        self._calls: list = []  # (DockPatrol, or None for a halt or undo, Chain) in flight
        self._logged: tuple = (None, '')  # (DockPatrol, phase) logged last

    @property
    def running(self) -> bool:
        """True while a dock patrol runs."""
        return self.patrol is not None and self.patrol.running

    def view(self) -> PatrolView | None:
        """Return state.dock_patrol: the last dock patrol, None before the first."""
        return None if self.patrol is None else self.patrol.view()

    def handlers(self, existing: dict) -> dict:
        """Return dock_patrol and, of existing, nav_start held and the commands that end it."""
        table = {NAME: self._start}
        if 'nav_start' in existing:
            table['nav_start'] = self._held(existing['nav_start'])
        for name, call in ENDERS.items():
            if name in existing:
                table[name] = self._ender(existing[name], call)
        return table

    def on_estop(self):
        """End a dock patrol at once, from any thread: the next tick halts its step."""
        if self.running:
            self.patrol.estop()

    def tick(self, now: float):
        """Take the answers of its calls, step the dock patrol and make the calls it asks for."""
        try:
            self._tick(now)
        except Exception:  # the state and the link go on; the dock patrol ends
            self._node.log.exception('dock patrol failed', throttle=5.0)
            if self.running:
                self.patrol.end('failed', 'internal error')

    def _tick(self, now: float):
        for entry in list(self._calls):
            patrol, chain = entry
            if patrol is not None and not patrol.running:  # ended: no next step (an undo may)
                chain.cut()
            result = chain.poll(now)
            if result is None:
                continue
            self._calls.remove(entry)
            ok, message, _ = result
            if patrol is not None:
                patrol.called(ok, message, now)
                self._send(patrol, now)
            elif not ok:
                self._node.log.warning('dock patrol: halting a step failed', reason=message)
        patrol = self.patrol
        if patrol is None:
            return
        if patrol.running:
            patrol.tick(self._seen(now), now)
        self._send(patrol, now)
        if (patrol, patrol.phase) != self._logged:
            self._logged = (patrol, patrol.phase)
            log = self._node.log.warning if patrol.phase == 'failed' else self._node.log.info
            log('dock patrol', phase=patrol.phase, detail=patrol.message)

    # commands -----------------------------------------------------------------------------

    def _start(self, command, now: float):
        view = self._commands.docking.view(now)
        facts = self._facts(view, now)
        why = PATROL if self.running else refusal(facts)
        if why is not None:
            self._commands.finish(command.id, False, why)
            return
        rests = on_dock(facts.docking, facts.charge)
        cfg = self._cfg
        patrol = DockPatrol(cfg.patrol_settle_sec, cfg.patrol_wait_sec, self._route(), rests, now)
        self.patrol = patrol
        self._node.log.info(NAME, id=command.id, route=patrol.route, on_dock=rests)

        def answer(job: DockPatrol, _now: float) -> bool:
            if job.answer is not None:
                self._commands.finish(command.id, *job.answer)
            return job.answer is not None

        self._commands.running(command.id, patrol, answer)  # dropped when the session ends
        self._send(patrol, now)

    def _held(self, handler):
        def run(command, now: float):
            if self.running:  # its route, or docking's, belongs to the dock patrol
                self._commands.finish(command.id, False, PATROL)
                return
            handler(command, now)

        return run

    def _ender(self, handler, call: str):
        def run(command, now: float):
            if self.running:
                self._node.log.warning('dock patrol ended', by=command.name, id=command.id)
                self.patrol.end('cancelled', f'ended by {command.name}', own=call)
                self._send(self.patrol, now)
            handler(command, now)

        return run

    # helpers ------------------------------------------------------------------------------

    def _send(self, patrol: DockPatrol, now: float):
        for call in patrol.take():
            own = call in OWN
            if call == START:  # the route the app shows: navigation/waypoints, as loaded last
                patrol.route = self._route() or patrol.route
                waypoints = list(self._commands.routes.waypoints)
                request = SetPath.Request(waypoints=waypoints, process=False, source=NAME)
                # resume: an e-stop released since holds the follower (no nav_resume on the dock)
                steps = [
                    Step(SetPath, 'navigation/set_path', request),
                    Step(Trigger, 'navigation/resume', Trigger.Request(), required=False),
                    Step(Trigger, 'navigation/start', Trigger.Request()),
                ]
            else:
                steps = [Step(Trigger, SERVICES[call], Trigger.Request())]
            timeout = self._cfg.patrol_wait_sec if own else self._timeout
            chain = Chain(self._clients, steps, timeout, now)
            self._calls.append((patrol if own else None, chain))

    def _route(self) -> str:
        """Return the file of the loaded route ('' not known)."""
        remembered = remembered_route(self._remember_file)
        if remembered:
            return os.path.basename(remembered)
        site, file = self._commands.routes.loaded
        return file if site and site == self._commands.sites.site else ''

    def _charge(self, view) -> str:
        """Return the driver's charge_state: the bridge's own, else docking's; a task first."""
        words = (self._inputs.charge, view.charge_state if view is not None else '')
        return next((word for word in words if charge_task(word)), words[0] or words[1])

    def _facts(self, view, now: float) -> Facts:
        control, nav, loc = self._inputs.control, self._inputs.nav, self._inputs.localization
        sites = self._commands.sites
        return Facts(
            docking=view.state if view is not None else '',
            charge=self._charge(view),
            estop=self._drive.estop_pending or (control is not None and control.estop),
            remote=control is not None and control.mode == 'remote',
            site=sites.site,
            has_point=sites.has_charging_point,
            mapping=sites.mapping_site is not None,
            localized=loc is not None and loc.state != 'none',
            loaded=bool(self._commands.routes.waypoints),
            nav=nav.state if nav is not None else '',
            holds=nav.reasons if nav is not None else (),
            other_route=sites.route_refusal() or '',
            changing=sites.changing(now),
        )

    def _seen(self, now: float) -> Seen:
        view = self._commands.docking.view(now)
        control, nav, loc = self._inputs.control, self._inputs.nav, self._inputs.localization
        charge = self._charge(view)
        stale = ''
        if not self._drive.status_fresh(now):
            stale = 'control status stale' if control is not None else 'no control status'
        remote = control is not None and control.mode == 'remote'
        localized = loc is not None and loc.state != 'none'
        return Seen(
            docking=view.state if view is not None else '',
            docking_message=view.message if view is not None else '',
            charge=charge,
            nav=nav.state if nav is not None else '',
            nav_message=nav.message if nav is not None else '',
            estop=control is not None and control.estop,
            wait=wait_reason(stale, remote, localized, charge),
        )
