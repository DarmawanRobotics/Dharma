"""Route commands of the handheld and the route stream, for the active site."""

from __future__ import annotations

import math
import os

from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_bridge.core.routes import (
    DELETED,
    NAME_RULE,
    NO_SITE,
    LoadCalls,
    RouteError,
    RouteTooLargeError,
    delete_route,
    file_refusal,
    list_routes,
    recorded_file,
    remembered_route,
    rename_route,
    route_file,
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


def dwell_seconds(value) -> float | None:
    """Return a stop point's dwell in seconds, or None unless a finite number above 0."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(value) and value > 0.0 else None


class Routes:
    """Track the active site, the recording and the loaded route; answer the route commands."""

    def __init__(self, node, commands, link, config):
        self._node, self._commands, self._link = node, commands, link
        self._lock = node.lock  # the bridge's lock: held by every caller but _on_waypoints
        self._sites_dir = config.commands.sites_dir
        self._loaded_route_file = config.commands.loaded_route_file
        self._max_points = config.telemetry.route_max_points
        self.site = ''
        self.recording = False  # the recorder has no status topic: tracked here
        self.recorded: str | None = None  # the file of that recording, from route/start's answer
        self.loaded = ('', '')  # (site, file) of the bridge's last load_route
        self.loads = LoadCalls()  # its load_route calls that the path loader may still work on
        self.points: list | None = None  # the loaded route, (x, y, dwell)
        self.waypoints: list = []  # the same, as navigation/waypoints sent it (dock_patrol)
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
            'delete_route': self._delete,
            'rename_route': self._rename,
        }

    def send_route(self, cause: int) -> bool:
        """Send the loaded route to the live session (lock held); False when there is none."""
        points, live = self.points, self._link.live
        if points is None or live is None:
            return False
        with self._lock.unlocked():  # the JSON and its segments outside the lock
            payload = route_payload(points, self._max_points)
            asdus = stream_asdus(TypeId.M_RP_NA_1, self._frames.next(), payload, cause)
        for i, asdu in enumerate(asdus):
            if i:
                self._lock.pause()  # one segment per hold, as the camera frames
            if self._link.live is not live:  # a new session gets the route when it opens
                return False
            self._link.send(asdu)
            self._node.flush()
        return True

    def _finish(self, live, cid: int, ok: bool, msg: str, data=None):
        """Answer the session that asked: not a newer one, opened while the lock was let go."""
        if self._link.live is live:
            self._commands.finish(cid, ok, msg, data)

    # topics -------------------------------------------------------------------------------

    def _on_site(self, msg: SiteStatus):
        if msg.site != self.site:
            self.recording = False  # the recorder ends a recording of another site
        self.site = msg.site

    def _on_saved(self, _msg: String):
        self.recording = False

    def _on_waypoints(self, msg: WaypointPath):
        points = [(w.x, w.y, float(w.dwell_sec)) for w in msg.waypoints]  # outside the lock
        with self._lock:
            self.waypoints = list(msg.waypoints)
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
        def done(ok: bool, response):
            if ok:  # the answer names the new route: 'recording <path>'
                self.recording, self.recorded = True, recorded_file(response.message)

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
        directory, site, live = self._routes_dir(), self.site, self._link.live
        if directory is None:
            self._commands.finish(command.id, False, NO_SITE)
            return
        with self._lock.unlocked():  # the directory and the JSON outside the lock
            routes = list_routes(directory)
        self._finish(live, command.id, True, f'{len(routes)} routes in {site}', routes)

    def _info(self, command, now: float):
        file = command.args.get('file')
        refusal = file_refusal(file)
        directory, live = self._routes_dir(), self._link.live
        if refusal is not None or directory is None:
            self._commands.finish(command.id, False, refusal or NO_SITE)
            return
        info, msg = None, file
        try:
            with self._lock.unlocked():  # the file, its parse and the JSON outside the lock
                info = route_info(directory, file)
        except RouteTooLargeError:
            msg = 'route too large for one answer'
        except RouteError as error:
            self._node.log.warning('route_info', file=file, error=str(error))
            msg = f'{file} cannot be read'
        self._finish(live, command.id, info is not None, msg, info)

    def _load(self, command, now: float):
        file = command.args.get('file')
        refusal = file_refusal(file)
        directory = self._routes_dir()
        if refusal is not None or directory is None:
            self._commands.finish(command.id, False, refusal or NO_SITE)
            return
        site = self.site
        call = self.loads.begin(os.path.realpath(os.path.join(directory, file)))

        def done(ok: bool, response):
            self.loads.end(call, ok, answered=response is not None)
            if ok:
                self.loaded = (site, file)

        request = LoadPath.Request(path=site_path(site, file))
        step = Step(LoadPath, 'navigation/load_path', request)
        if not self._commands.chain(command.id, [step], now, {'file': file}, done=done).sent:
            self.loads.forget(call)  # navigation/load_path is not available

    def _get(self, command, now: float):
        live = self._link.live
        sent = self.send_route(Cause.REQUEST)
        self._finish(live, command.id, sent, 'route sent' if sent else 'no route loaded')

    def _delete(self, command, now: float):
        file = command.args.get('file')
        refusal = file_refusal(file)
        directory = self._routes_dir()
        if refusal is None and directory is not None:
            refusal = self._in_use(directory, file)
        if refusal is not None or directory is None:
            self._commands.finish(command.id, False, refusal or NO_SITE)
            return
        try:
            kept = delete_route(directory, file)
        except FileNotFoundError:
            self._commands.finish(command.id, False, f'no route {file} in {self.site}')
            return
        except OSError as error:
            self._node.log.warning('route not deleted', file=file, error=str(error))
            self._commands.finish(command.id, False, f'{file} could not be deleted')
            return
        self._node.log.info('route deleted', site=self.site, file=file, kept=f'{DELETED}/{kept}')
        self._commands.finish(command.id, True, f'deleted {file}', {'file': file})

    def _rename(self, command, now: float):
        file, new = command.args.get('file'), route_file(command.args.get('to'))
        refusal = file_refusal(file) or (NAME_RULE if new is None else None)
        if refusal is None and new == file:
            refusal = f'{file} already has that name'
        directory = self._routes_dir()
        if refusal is None and directory is not None:
            refusal = self._rename_refusal(directory, file, new)
        if refusal is not None or directory is None:
            self._commands.finish(command.id, False, refusal or NO_SITE)
            return
        try:
            rename_route(directory, file, new)
        except FileNotFoundError:
            self._commands.finish(command.id, False, f'no route {file} in {self.site}')
            return
        except FileExistsError:
            self._commands.finish(command.id, False, f'{new} already exists')
            return
        except OSError as error:
            self._node.log.warning('route not renamed', file=file, to=new, error=str(error))
            self._commands.finish(command.id, False, f'{file} could not be renamed')
            return
        self._node.log.info('route renamed', site=self.site, file=file, to=new)
        self._commands.finish(command.id, True, f'renamed {file} to {new}', {'file': new})

    def _rename_refusal(self, directory: str, file: str, new: str) -> str | None:
        """Return why file may not get the name new now, or None; the rename checks it again."""
        in_use = self._in_use(directory, file)
        if in_use is not None:
            return in_use
        if not os.path.isfile(os.path.join(directory, file)):
            return f'no route {file} in {self.site}'
        if os.path.lexists(os.path.join(directory, new)):
            return f'{new} already exists'
        return self._in_use(directory, new)

    def _in_use(self, directory: str, file: str) -> str | None:
        """Return why the route file may not change now (recorded, loaded, loading), or None."""
        if self.recording and self.recorded is None:
            return 'a route is being recorded: stop the recording first'
        if self.recording and file == self.recorded:
            return f'{file} is being recorded: stop the recording first'
        path = os.path.realpath(os.path.join(directory, file))
        if path == self._loaded_path(directory):
            return f'{file} is the loaded route: load another route first'
        return self.loads.refusal(path, file)  # the path loader remembers it only once loaded

    def _loaded_path(self, directory: str) -> str | None:
        """Return the real path of the loaded route, or None when the bridge cannot tell."""
        remembered = remembered_route(self._loaded_route_file)
        if remembered is not None:
            return remembered
        site, file = self.loaded  # without the path loader's file: the bridge's own load_route
        if not file or site != self.site:
            return None
        return os.path.realpath(os.path.join(directory, file))
