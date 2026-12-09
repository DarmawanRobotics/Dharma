"""Sites of the handheld: the site commands, the site state and guards on the route commands."""

from __future__ import annotations

import math
import os

from std_srvs.srv import Trigger

from dharma_bridge.core.sites import (
    ACTIVE,
    MISSING,
    NO_STATUS,
    NOT_MAPPING,
    REMAP,
    MappingView,
    SiteView,
    busy_refusal,
    flag_refusal,
    name_refusal,
    site_dir,
)
from dharma_bridge.utils.clients import Clients, Step
from dharma_bridge.utils.site_files import SiteFiles
from dharma_bridge.utils.site_guards import SiteGuards
from dharma_bridge.utils.site_jobs import (
    HOLD_CHANGE,
    HOLD_TAGS,
    Holds,
    LoadJob,
    StopJob,
    clean_judge,
    quietly,
)
from dharma_interfaces.msg import MappingStatus, SiteStatus, WaypointPath
from dharma_interfaces.srv import StartMapping
from dharma_utils.ros import LATCHED


class Sites(SiteGuards, SiteFiles):
    """Follow the active site and its mapping; answer the site commands, guard the routes."""

    def __init__(self, node, commands, link, inputs, config):
        cfg = config.commands
        self._node, self._commands, self._link, self._inputs = node, commands, link, inputs
        self._sites_dir, self._remember_file = cfg.sites_dir, cfg.loaded_route_file
        self._long, self._short = cfg.long_call_timeout_sec, cfg.call_timeout_sec
        self._clients = Clients(node)
        self.site = ''  # the active site, as site/status names it ('' none)
        self.mapping_site: str | None = None  # the site being mapped, None while not mapping
        self.has_charging_point = False  # the active site has one (site/status)
        self._heard = False  # a site/status arrived: the site manager runs (or ran)
        self._figures: dict = {}  # site -> MappingView of its last active mapping/status
        # the active site when navigation/waypoints came; '' once the site (or its map) changed
        # since: the follower holds no route of this map then, as far as the bridge knows
        self._loaded_in: str | None = None
        self._early = False  # navigation/waypoints came before the first site/status
        self._holds = Holds()  # a site change or a record_tags of this bridge, until it ends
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

    @property
    def holds(self) -> Holds:
        """What this bridge's own jobs hold: a site change, a tag recording."""
        return self._holds

    @property
    def heard(self) -> bool:
        """True once a site/status arrived: the site manager runs (or ran)."""
        return self._heard

    def changing(self, now: float) -> bool:
        """Return True while a load_site or mapping_start of this bridge runs."""
        return self._holds.held(HOLD_CHANGE, now)

    def busy(self, now: float) -> str | None:
        """Return why the active site may not change now (the busy rule), or None."""
        nav, control = self._inputs.nav, self._inputs.control
        docking = self._commands.docking.view(now)  # None: docking/status stale or not heard
        return busy_refusal(
            nav.state if nav is not None else '',
            self._commands.routes.recording,
            docking.state if docking is not None else '',
            control.docking_source if control is not None else '',
            self._inputs.charge,
            self.mapping_site,
            self.changing(now),
            self._holds.held(HOLD_TAGS, now),
            self._commands.patrol.running,
        )

    def abandon(self):
        """Poll on, unanswered, the jobs of the ended session that lift a hold when they end."""
        for job, end in self._holds.jobs():
            self._commands.unanswered(job, quietly(end))

    # topics -------------------------------------------------------------------------------

    def _on_status(self, msg: SiteStatus):
        was_mapping = self.mapping_site is not None
        if self._heard and msg.site != self.site:
            self._loaded_in = ''  # a route of the new site is loaded next
        self._heard, self.site = True, msg.site
        self.has_charging_point = bool(msg.has_charging_point)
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

    def _set_site(self, site: str, mapping: bool = False, new_map: bool = False):
        """Take site as the active one (mapped; from the start) at once: site/status follows."""
        if site != self.site or new_map:
            self._loaded_in = ''  # another map: a route of it is loaded next
        self.site = site
        if mapping:
            self.mapping_site = site
        self._rebuild()

    # site commands ------------------------------------------------------------------------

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

        def done(ok: bool, _response=None):
            self._holds.end(HOLD_CHANGE, token)
            if ok:
                self._set_site(site, mapping=True, new_map=reset)

        request = StartMapping.Request(site=site, reset=reset)
        step = Step(StartMapping, 'mapping/start', request, judge=clean_judge)
        self._node.log.info('mapping_start', site=site, reset=reset, id=command.id)
        data, long = {'site': site}, self._long
        job = self._commands.chain(command.id, [step], now, data, done=done, timeout=long)
        self._holds.track(token, job, done)

    def _mapping_save(self, command, now: float):
        site = self.mapping_site
        if site is None:
            self._refuse(command, NOT_MAPPING)
            return

        def judge(response) -> tuple:
            ok, message = clean_judge(response)
            return ok, f'map of {site} saved' if ok else message

        step = Step(Trigger, 'mapping/save', Trigger.Request(), judge=judge)
        self._commands.chain(command.id, [step], now, {'site': site}, timeout=self._long)

    def _mapping_stop(self, command, now: float):
        save = command.args.get('save', False)
        refusal = flag_refusal('save', save)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        self._run(command.id, StopJob(self._clients, self.mapping_site, save, self._long, now))

    # helpers ------------------------------------------------------------------------------

    def _refuse(self, command, refusal: str):
        self._commands.finish(command.id, False, refusal)

    def _finish(self, live, cid: int, ok: bool, msg: str, data=None):
        """Answer the session that asked: not a newer one, opened while the lock was let go."""
        if self._link.live is live:
            self._commands.finish(cid, ok, msg, data)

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
        """Hold a site change of this bridge (until it ends); return its token."""
        return self._holds.begin(HOLD_CHANGE, now, self._long + self._short + 1.0)

    def _run(self, cid: int, job, token=None):
        """Answer running and poll job until it answers; token: the site change it ends."""

        def end(_ok: bool = True):
            self._holds.end(HOLD_CHANGE, token)

        if token is not None:
            self._holds.track(token, job, end)

        def poll(running, now: float) -> bool:
            result = running.poll(now)
            if result is None:
                return False
            end()
            self._commands.finish(cid, *result)
            return True

        self._commands.running(cid, job, poll)
