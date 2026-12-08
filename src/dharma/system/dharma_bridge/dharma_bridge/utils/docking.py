"""Docking commands of the handheld (mark_dock, dock_start, dock_stop, dock_cancel)."""

from __future__ import annotations

import time

from std_srvs.srv import Trigger

from dharma_bridge.core.docking import WORDS, DockingView, docking_view, mark_refusal
from dharma_bridge.utils.clients import Step
from dharma_bridge.utils.routes import NO_SITE
from dharma_interfaces.msg import DockingStatus
from dharma_interfaces.srv import SetChargingPoint
from dharma_utils.ros import LATCHED

NAMES = ('mark_dock', 'dock_start', 'dock_stop', 'dock_cancel')  # offered with docking_node
SERVICES = {'dock_start': 'docking/dock', 'dock_stop': 'docking/undock',
            'dock_cancel': 'docking/cancel'}  # fmt: skip
NOT_LOCALIZED = 'not localized: the charging point is a map pose'
STATE_NAMES = {getattr(DockingStatus, name): name for name in WORDS}


def set_point_answer(response) -> tuple[bool, str]:
    """Judge site/set_charging_point: the app's words on success, the reason otherwise."""
    if response.success:
        return True, 'charging point set'
    return False, response.message


class DockCommands:
    """The docking commands and the last docking/status for state.docking."""

    def __init__(self, node, commands, inputs, config):
        self._node, self._commands, self._inputs = node, commands, inputs
        self._cfg = config.docking
        self._status: tuple | None = None  # (DockingView, monotonic time)
        node.create_subscription(
            DockingStatus, 'docking/status', node.guarded(self._on_status), LATCHED
        )

    @property
    def available(self) -> bool:
        """True once docking/status was heard: docking_node runs."""
        return self._status is not None

    def view(self, now: float) -> DockingView | None:
        """Return docking/status in words; None never heard or older than status_timeout_sec."""
        if self._status is None:
            return None
        view, at = self._status
        return view if now - at <= self._cfg.status_timeout_sec else None

    def handlers(self) -> dict:
        """Return the docking command handlers."""
        handlers = {name: self._trigger(service) for name, service in SERVICES.items()}
        return {'mark_dock': self._mark, **handlers}

    def _on_status(self, msg: DockingStatus):
        name = STATE_NAMES.get(msg.state, '')
        view = docking_view(name, msg.message, msg.charging, msg.charge_state)
        self._status = (view, time.monotonic())

    def _trigger(self, service: str):
        def run(command, now: float):
            self._node.log.info(command.name, id=command.id)
            step = Step(Trigger, service, Trigger.Request())
            self._commands.chain(command.id, [step], now)

        return run

    def _mark(self, command, now: float):
        """Store the robot's map pose as the active site's charging point."""
        loc = self._inputs.localization
        refusal = ''
        if not self._commands.routes.site:
            refusal = NO_SITE
        elif loc is None or loc.state == 'none':
            refusal = NOT_LOCALIZED
        else:
            # not on the dock but in front of it: docking/status, else the bridge's charge_state
            refusal = mark_refusal(self.view(now), self._inputs.charge)
        pose, why = (None, '') if refusal else self._inputs.map_pose(self._cfg.pose_max_age_sec)
        if not refusal and pose is None:
            refusal = f'no robot pose in the map: {why}'
        if refusal:
            self._commands.finish(command.id, False, refusal)
            return
        request = SetChargingPoint.Request(x=pose.x, y=pose.y, yaw=pose.yaw)
        step = Step(SetChargingPoint, 'site/set_charging_point', request, judge=set_point_answer)
        data = {'x': round(pose.x, 3), 'y': round(pose.y, 3), 'yaw': round(pose.yaw, 3)}
        self._node.log.info('mark_dock', id=command.id, **data)
        self._commands.chain(command.id, [step], now, data)
