"""Route commands of the handheld and the route stream, for the active site."""

from __future__ import annotations

import math

from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_bridge.core.routes import (
    RouteError,
    RouteTooLargeError,
    file_refusal,
    list_routes,
    route_info,
    site_path,
)
from dharma_bridge.core.streams import FrameCounter, route_payload, stream_asdus
from dharma_bridge.core.types import Cause, TypeId
from dharma_bridge.utils.clients import Step
from dharma_interfaces.msg import SiteStatus, WaypointPath
from dharma_interfaces.srv import LoadPath, MarkStopPoint
from dharma_utils.io import PathError, SiteLayout
from dharma_utils.ros import EVENTS, LATCHED

NO_SITE = 'no active site: load a site first'


def dwell_seconds(value) -> float | None:
    """Return a stop point's dwell in seconds, or None unless a finite number above 0."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(value) and value > 0.0 else None


class Routes:
    """Track the active site, the recording and the loaded route; answer the route commands."""

    def __init__(self, node, commands, link, config):
        self._node, self._commands, self._link = node, commands, link
        self._sites_dir = config.commands.sites_dir
        self._max_points = config.telemetry.route_max_points
        self.site = ''
        self.recording = False  # the recorder has no status topic: tracked here
        self.points: list | None = None  # the loaded route, (x, y, dwell)
        self._frames = FrameCounter()
        guard = node.guarded
        sub = node.create_subscription
        sub(SiteStatus, 'site/status', guard(self._on_site), LATCHED)
        sub(String, 'route/saved', guard(self._on_saved), EVENTS)
        sub(WaypointPath, 'navigation/waypoints', guard(self._on_waypoints), LATCHED)

    def handlers(self) -> dict:
        """Return the route command handlers."""
        return {
            'record_start': self._record_start,
            'record_stop': self._record_stop,
            'mark_stop': self._mark_stop,
            'list_routes': self._list,
            'route_info': self._info,
            'load_route': self._load,
            'get_route': self._get,
        }

    def send_route(self, cause: int) -> bool:
        """Send the loaded route to the live session; False when there is none."""
        if self.points is None or self._link.live is None:
            return False
        payload = route_payload(self.points, self._max_points)
        for asdu in stream_asdus(TypeId.M_RP_NA_1, self._frames.next(), payload, cause):
            self._link.send(asdu)
        return True

    # topics -------------------------------------------------------------------------------

    def _on_site(self, msg: SiteStatus):
        if msg.site != self.site:
            self.recording = False  # the recorder ends a recording of another site
        self.site = msg.site

    def _on_saved(self, _msg: String):
        self.recording = False

    def _on_waypoints(self, msg: WaypointPath):
        points = [(w.x, w.y, float(w.dwell_sec)) for w in msg.waypoints]
        if points != self.points:
            self.points = points
            self.send_route(Cause.SPONTANEOUS)

    # commands -----------------------------------------------------------------------------

    def _routes_dir(self) -> str | None:
        try:
            return SiteLayout(self._sites_dir, self.site).routes if self.site else None
        except PathError:
            return None

    def _record_start(self, command, now: float):
        def done(ok: bool, _response):
            self.recording = self.recording or ok

        step = Step(Trigger, 'route/start', Trigger.Request())
        self._commands.chain(command.id, [step], now, done=done)

    def _record_stop(self, command, now: float):
        def done(_ok: bool, response):
            if response is not None:  # answered: the recorder is not recording any more
                self.recording = False

        step = Step(Trigger, 'route/stop', Trigger.Request())
        self._commands.chain(command.id, [step], now, done=done)

    def _mark_stop(self, command, now: float):
        dwell = dwell_seconds(command.args.get('dwell'))
        if dwell is None:
            self._commands.finish(command.id, False, 'dwell must be seconds above 0')
            return
        step = Step(MarkStopPoint, 'route/mark_stop_point', MarkStopPoint.Request(dwell_sec=dwell))
        self._commands.chain(command.id, [step], now)

    def _list(self, command, now: float):
        directory = self._routes_dir()
        if directory is None:
            self._commands.finish(command.id, False, NO_SITE)
            return
        routes = list_routes(directory)
        self._commands.finish(command.id, True, f'{len(routes)} routes in {self.site}', routes)

    def _info(self, command, now: float):
        file = command.args.get('file')
        refusal = file_refusal(file)
        directory = self._routes_dir()
        if refusal is not None or directory is None:
            self._commands.finish(command.id, False, refusal or NO_SITE)
            return
        try:
            info = route_info(directory, file)
        except RouteTooLargeError:
            self._commands.finish(command.id, False, 'route too large for one answer')
            return
        except RouteError as error:
            self._node.log.warning('route_info', file=file, error=str(error))
            self._commands.finish(command.id, False, f'{file} cannot be read')
            return
        self._commands.finish(command.id, True, file, info)

    def _load(self, command, now: float):
        file = command.args.get('file')
        refusal = file_refusal(file)
        if refusal is not None or self._routes_dir() is None:
            self._commands.finish(command.id, False, refusal or NO_SITE)
            return
        request = LoadPath.Request(path=site_path(self.site, file))
        step = Step(LoadPath, 'navigation/load_path', request)
        self._commands.chain(command.id, [step], now, {'file': file})

    def _get(self, command, now: float):
        if not self.send_route(Cause.REQUEST):
            self._commands.finish(command.id, False, 'no route loaded')
            return
        self._commands.finish(command.id, True, 'route sent')
