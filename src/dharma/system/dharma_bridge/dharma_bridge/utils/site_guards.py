"""Route commands with sites: another site's routes read-only, the rest the active site's only."""

from __future__ import annotations

import os

from std_srvs.srv import Trigger

from dharma_bridge.core.routes import (
    RouteError,
    RouteTooLargeError,
    file_refusal,
    list_routes,
    remembered_route,
    route_info,
)
from dharma_bridge.core.sites import (
    CHANGING,
    MISSING,
    NOT_ACTIVE,
    name_refusal,
    route_refusal,
    site_dir,
)
from dharma_bridge.utils import estimation
from dharma_bridge.utils.clients import Step
from dharma_bridge.utils.site_jobs import HOLD_TAGS

READERS = ('list_routes', 'route_info')  # with another site: read here, read-only
WRITERS = ('load_route', 'delete_route', 'rename_route')  # the active site's routes only
DRIVING = ('nav_start', 'nav_resume')  # only while the loaded route is the active site's


class SiteGuards:
    """The guards of Sites (a mixin: it uses the state and helpers of Sites)."""

    def guarded(self, existing: dict) -> dict:
        """Return guarded versions of the route, recording and navigation commands in existing."""
        wraps = dict.fromkeys(READERS, self._reader)
        wraps.update(dict.fromkeys(WRITERS, self._writer))
        wraps.update(dict.fromkeys(DRIVING, self._driving))
        wraps.update(record_start=self._recording, record_tags=self._tags)
        wraps.update(dict.fromkeys(estimation.DOCK_POSE, self._recording))  # the active site's
        return {
            name: wrap(name, existing[name]) for name, wrap in wraps.items() if name in existing
        }

    def _reader(self, name: str, handler):
        def run(command, now: float):
            site = command.args.get('site')
            if site is None:
                handler(command, now)
                return
            refusal = name_refusal('site', site)
            if refusal is None and site == self._commands.routes.site:
                handler(command, now)  # the active site: as without a site
                return
            if refusal is None and not self._exists(site):
                refusal = MISSING.format(site)
            if refusal is not None:
                self._refuse(command, refusal)
                return
            directory = os.path.join(site_dir(self._sites_dir, site), 'routes')
            if name == 'list_routes':
                live = self._link.live
                with self._node.lock.unlocked():  # the directory and the JSON outside the lock
                    routes = list_routes(directory)
                self._finish(live, command.id, True, f'{len(routes)} routes in {site}', routes)
            else:
                self._info(command, directory)

        return run

    def _info(self, command, directory: str):
        """Answer route_info from a directory that is not the active site's, as Routes does."""
        file = command.args.get('file')
        refusal = file_refusal(file)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        info, msg, live = None, file, self._link.live
        try:
            with self._node.lock.unlocked():  # the file, its parse and the JSON outside the lock
                info = route_info(directory, file)
        except RouteTooLargeError:
            msg = 'route too large for one answer'
        except RouteError as error:
            self._node.log.warning('route_info', file=file, error=str(error))
            msg = f'{file} cannot be read'
        self._finish(live, command.id, info is not None, msg, info)

    def _writer(self, name: str, handler):
        def run(command, now: float):
            site = command.args.get('site')
            # the routes directory follows site/status, which the site manager publishes inside
            # site/load, before load_site answers: a route without site could be another site's
            refusal = CHANGING if self.changing(now) else None
            if refusal is None and site is not None:
                refusal = name_refusal('site', site)
                active = site == self.site and site == self._commands.routes.site
                refusal = refusal or (None if active else NOT_ACTIVE.format(site))
            if refusal is not None:
                self._refuse(command, refusal)
                return
            handler(command, now)

        return run

    def _recording(self, _name: str, handler):
        def run(command, now: float):
            if self.changing(now):
                self._refuse(command, CHANGING)
                return
            handler(command, now)

        return run

    def route_refusal(self) -> str | None:
        """Return why the follower's route may not run in the active site now, or None."""
        remembered = remembered_route(self._remember_file)
        return route_refusal(self.site, self._sites_dir, remembered, self._loaded_in)

    def _driving(self, _name: str, handler):
        def run(command, now: float):
            refusal = self.route_refusal()
            if refusal is not None:
                self._refuse(command, refusal)
                return
            handler(command, now)

        return run

    def _tags(self, _name: str, _handler):
        return self._record_tags  # estimation's record_tags, with its end noted

    def _record_tags(self, command, now: float):
        if self.changing(now):
            self._refuse(command, CHANGING)
            return
        token = self._holds.begin(HOLD_TAGS, now, self._long + 1.0)

        def done(_ok: bool, _response=None):
            self._holds.end(HOLD_TAGS, token)

        step = Step(Trigger, estimation.SERVICES['record_tags'], Trigger.Request())
        job = self._commands.chain(command.id, [step], now, done=done, timeout=self._long)
        self._holds.track(token, job, done)
