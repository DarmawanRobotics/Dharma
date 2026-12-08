"""Sites of the handheld: the site commands, the site state and guards on the route commands."""

from __future__ import annotations

import math
import os

from std_srvs.srv import Trigger

from dharma_bridge.core.sites import (
    ACTIVE,
    EXISTS,
    MISSING,
    NO_STATUS,
    NOT_MAPPING,
    REMAP,
    SAME_NAME,
    TRASH,
    MappingView,
    SiteView,
    busy_refusal,
    flag_refusal,
    name_refusal,
    site_dir,
    site_list,
    trash_path,
)
from dharma_bridge.utils.clients import Clients, Step
from dharma_bridge.utils.site_guards import SiteGuards
from dharma_bridge.utils.site_jobs import LoadJob, StopJob, clean_judge
from dharma_interfaces.msg import MappingStatus, SiteStatus, WaypointPath
from dharma_interfaces.srv import StartMapping
from dharma_utils.io import expand, fsync_dir
from dharma_utils.ros import LATCHED


class Sites(SiteGuards):
    """Follow the active site and its mapping; answer the site commands, guard the routes."""

    def __init__(self, node, commands, inputs, config):
        cfg = config.commands
        self._node, self._commands, self._inputs = node, commands, inputs
        self._sites_dir, self._remember_file = cfg.sites_dir, cfg.loaded_route_file
        self._long, self._short = cfg.long_call_timeout_sec, cfg.call_timeout_sec
        self._clients = Clients(node)
        self.site = ''  # the active site, as site/status names it ('' none)
        self.mapping_site: str | None = None  # the site being mapped, None while not mapping
        self._heard = False  # a site/status arrived: the site manager runs (or ran)
        self._figures: dict = {}  # site -> MappingView of its last active mapping/status
        self._loaded_in: str | None = None  # the active site when navigation/waypoints came
        self._early = False  # navigation/waypoints came before the first site/status
        self._change: tuple | None = None  # (token, deadline) of a load_site or mapping_start
        self._tags_until = 0.0  # record_tags runs until it answers, at most until then
        self._view = SiteView()
        guard, sub = node.guarded, node.create_subscription
        sub(SiteStatus, 'site/status', guard(self._on_status), LATCHED)
        sub(MappingStatus, 'mapping/status', guard(self._on_mapping), LATCHED)
        sub(WaypointPath, 'navigation/waypoints', guard(self._on_waypoints), LATCHED)

    def handlers(self, existing: dict) -> dict:
        """Return the site commands and, of the commands in existing, their guarded versions."""
        table = {
            'list_sites': self._list_sites,
            'load_site': self._load_site,
            'mapping_start': self._mapping_start,
            'mapping_save': self._mapping_save,
            'mapping_stop': self._mapping_stop,
            'rename_site': self._rename_site,
            'delete_site': self._delete_site,
        }
        table.update(self.guarded(existing))
        return table

    def view(self) -> SiteView:
        """Return the site state of the next state message (immutable, rebuilt on a change)."""
        return self._view

    def changing(self, now: float) -> bool:
        """Return True while a load_site or mapping_start of this bridge runs."""
        return self._change is not None and now < self._change[1]

    def busy(self, now: float) -> str | None:
        """Return why the active site may not change now (the busy rule), or None."""
        nav, control = self._inputs.nav, self._inputs.control
        return busy_refusal(
            nav.state if nav is not None else '',
            self._commands.routes.recording,
            control.docking_source if control is not None else '',
            self._inputs.charge,
            self.mapping_site,
            self.changing(now),
            now < self._tags_until,
        )

    # topics -------------------------------------------------------------------------------

    def _on_status(self, msg: SiteStatus):
        was_mapping = self.mapping_site is not None
        self._heard, self.site = True, msg.site
        self.mapping_site = msg.site if msg.mapping else None
        if self.mapping_site is not None:  # the figures of this site only
            self._figures = {k: v for k, v in self._figures.items() if k == msg.site}
        elif was_mapping:  # the session ended: the next one starts without figures
            self._figures = {}
        if self._early:  # the route came first: taken as loaded in this site
            self._loaded_in, self._early = msg.site, False
        self._rebuild()

    def _on_mapping(self, msg: MappingStatus):
        if not msg.active or self.mapping_site not in (None, msg.site):
            return  # not mapping, or not the site being mapped
        area = float(msg.known_area_m2)
        area = round(area, 1) if math.isfinite(area) else None
        self._figures = {msg.site: MappingView(msg.site, int(msg.scans), int(msg.rejected), area)}
        self._rebuild()

    def _on_waypoints(self, _msg: WaypointPath):
        if self._heard:
            self._loaded_in = self.site
        else:
            self._early = True

    def _rebuild(self):
        mapped = self.mapping_site
        mapping = None if mapped is None else self._figures.get(mapped, MappingView(mapped))
        self._view = SiteView(self.site, mapping)

    def _set_site(self, site: str, mapping: bool = False):
        """Take site as the active one (and mapped) at once: its site/status follows."""
        self.site = site
        if mapping:
            self.mapping_site = site
        self._rebuild()

    # site commands ------------------------------------------------------------------------

    def _list_sites(self, command, now: float):
        count, entries = site_list(self._sites_dir, self.site)
        self._commands.finish(command.id, True, f'{count} sites', entries)

    def _load_site(self, command, now: float):
        site, origin = command.args.get('site'), command.args.get('origin', False)
        refusal = name_refusal('site', site) or flag_refusal('origin', origin)
        refusal = refusal or self._known(site) or self.busy(now)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        if site == self.site and not origin:
            data = {'site': site, 'localized': False}
            self._commands.finish(command.id, True, f'{site} is already the active site', data)
            return
        load = site != self.site
        timeouts = (self._long, self._short)
        job = LoadJob(self._clients, site, origin, timeouts, now, load=load, loaded=self._set_site)
        self._node.log.info('load_site', site=site, origin=origin, id=command.id)
        self._run(command.id, job, self._begin(now))

    def _mapping_start(self, command, now: float):
        site, reset = command.args.get('site'), command.args.get('reset', False)
        refusal = name_refusal('site', site) or flag_refusal('reset', reset)
        refusal = refusal or (None if self._heard else NO_STATUS) or self.busy(now)
        if refusal is None and not reset and site != self.site and self._exists(site):
            refusal = REMAP.format(site)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        token = self._begin(now)

        def done(ok: bool, _response):
            self._end(token)
            if ok:
                self._set_site(site, mapping=True)

        request = StartMapping.Request(site=site, reset=reset)
        step = Step(StartMapping, 'mapping/start', request, judge=clean_judge)
        self._node.log.info('mapping_start', site=site, reset=reset, id=command.id)
        self._commands.chain(
            command.id, [step], now, {'site': site}, done=done, timeout=self._long
        )

    def _mapping_save(self, command, now: float):
        site = self.mapping_site
        if site is None:
            self._refuse(command, NOT_MAPPING)
            return

        def judge(response) -> tuple:
            ok, message = clean_judge(response)
            return ok, f'map of {site} saved' if ok else message

        step = Step(Trigger, 'mapping/save', Trigger.Request(), judge=judge)
        self._commands.chain(command.id, [step], now, {'site': site})

    def _mapping_stop(self, command, now: float):
        save = command.args.get('save', False)
        refusal = flag_refusal('save', save)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        self._run(command.id, StopJob(self._clients, self.mapping_site, save, self._short, now))

    def _rename_site(self, command, now: float):
        site, to = command.args.get('site'), command.args.get('to')
        refusal = name_refusal('site', site) or name_refusal('to', to) or self._other(site)
        if refusal is None and to == site:
            refusal = SAME_NAME.format(site)
        if refusal is None and os.path.lexists(site_dir(self._sites_dir, to)):
            refusal = EXISTS.format(to)
        refusal = refusal or self.busy(now)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        root = expand(self._sites_dir)
        try:  # rebased onto the route commands: core/routes.rename_no_replace instead
            os.rename(os.path.join(root, site), os.path.join(root, to))
            fsync_dir(root)
        except OSError as error:
            self._node.log.warning('site not renamed', site=site, to=to, error=str(error))
            self._refuse(command, f'{site} could not be renamed')
            return
        self._node.log.info('site renamed', site=site, to=to)
        self._commands.finish(command.id, True, f'renamed {site} to {to}', {'site': to})

    def _delete_site(self, command, now: float):
        site = command.args.get('site')
        refusal = name_refusal('site', site) or self._other(site) or self.busy(now)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        root = expand(self._sites_dir)
        try:
            os.makedirs(os.path.join(root, TRASH), exist_ok=True)
            target = trash_path(self._sites_dir, site)  # the bridge alone writes the trash
            if target is None:
                raise OSError(f'no free name for {site} in {TRASH}')
            os.rename(os.path.join(root, site), target)
            fsync_dir(os.path.dirname(target))
            fsync_dir(root)
        except OSError as error:
            self._node.log.warning('site not deleted', site=site, error=str(error))
            self._refuse(command, f'{site} could not be deleted')
            return
        kept = os.path.relpath(target, root)
        self._node.log.info('site deleted', site=site, kept=kept)
        self._commands.finish(command.id, True, f'deleted {site}', {'site': site})

    # helpers ------------------------------------------------------------------------------

    def _refuse(self, command, refusal: str):
        self._commands.finish(command.id, False, refusal)

    def _exists(self, site: str) -> bool:
        return os.path.isdir(site_dir(self._sites_dir, site))

    def _known(self, site: str) -> str | None:
        """Return why site cannot be loaded: no site status, no such site; else None."""
        if not self._heard:
            return NO_STATUS
        return None if self._exists(site) else MISSING.format(site)

    def _other(self, site: str) -> str | None:
        """Return why site cannot be renamed or deleted, before the busy rule; else None."""
        refusal = self._known(site)
        return ACTIVE.format(site) if refusal is None and site == self.site else refusal

    def _begin(self, now: float) -> object:
        """Note a site change of this bridge; return its token for _end."""
        token = object()
        self._change = (token, now + self._long + self._short + 1.0)  # a session end drops it
        return token

    def _end(self, token):
        if self._change is not None and self._change[0] is token:
            self._change = None

    def _run(self, cid: int, job, token=None):
        """Answer running and poll job until it answers; token: the site change it ends."""

        def poll(running, now: float) -> bool:
            result = running.poll(now)
            if result is None:
                return False
            self._end(token)
            self._commands.finish(cid, *result)
            return True

        self._commands.running(cid, job, poll)
