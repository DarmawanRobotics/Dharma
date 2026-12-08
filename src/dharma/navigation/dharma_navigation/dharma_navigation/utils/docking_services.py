"""docking/dock, docking/undock and docking/cancel of docking_node: which docking answers."""

from __future__ import annotations

from dharma_navigation.core.docking.site import choose_mode, dock_frame
from dharma_navigation.core.docking.state import BUSY, CHARGING_POINT, TAG, D
from dharma_utils.ros.time import monotonic


class DockServices:
    """The Trigger services of docking_node; mixed into DockingNode (uses its state)."""

    def on_dock(self, request, response):
        """Service: dock at the site's dock tag, else at its charging point (config mode)."""
        response.success, response.message = self.dock()
        self.log.info('dock requested', ok=response.success, mode=self.mode,
                      detail=response.message)  # fmt: skip
        return response

    def dock(self) -> tuple[bool, str]:
        """Start the docking the site allows; refuse while one runs or the robot is docked."""
        tag, point, cfg = self.tag, self.point, self.config.value
        if self.io is not None and not point.resting():
            return point.dock(self.point_inputs(monotonic()))  # its own busy answer
        if tag.state in BUSY:
            return False, f'busy (tag docking {tag.state.name}): dock_cancel first'
        if tag.on_dock or tag.state is D.DOCKED:
            return False, 'docked (tag docking): dock_stop first'
        site, tags = self.site if self.site is not None else (None, ())
        sites = self.io.site if self.io is not None else None
        mode, frame, why = choose_mode(cfg.mode, site, tags, sites)
        if mode == TAG:
            ok, message = tag.dock(frame)
            if ok:
                point.reset()
                self.active, self.mode = tag, TAG
                self.hooks.stop_navigation()
                self.pose_input()  # the TF listener starts before the first tick needs it
            return ok, message
        if self.io is None:
            return False, why
        ok, message = point.dock(self.point_inputs(monotonic()), refusal=why)
        if ok:
            if tag.state is D.FAILED:
                tag.cancel('idle')
            self.active, self.mode = point, CHARGING_POINT
        return ok, message

    def on_undock(self, request, response):
        """Service: leave the dock (the docking that runs, else the one the site uses)."""
        fsm = self.undocking()
        if fsm is self.point:
            ok, message = self.point.undock(self.point_inputs(monotonic()))
        else:
            ok, message = self.tag.undock()
        if ok:
            self.active, self.mode = fsm, CHARGING_POINT if fsm is self.point else TAG
        response.success, response.message = ok, message
        self.log.info('undock requested', ok=ok, mode=self.mode, detail=message)
        return response

    def undocking(self):
        """Return the docking that undocks: the active one, else the one the site uses."""
        if self.io is None:
            return self.tag
        if self.active.state is not D.IDLE:
            return self.active
        site, tags = self.site if self.site is not None else (None, ())
        if self.config.mode != CHARGING_POINT and dock_frame(site, tags)[0]:
            return self.tag
        return self.point

    def on_cancel(self, request, response):
        """Service: stop docking (charging point: never the robot's own program)."""
        response.success, response.message = self.active.cancel('cancelled by docking/cancel')
        self.log.info('docking cancel', ok=response.success, detail=response.message)
        return response
