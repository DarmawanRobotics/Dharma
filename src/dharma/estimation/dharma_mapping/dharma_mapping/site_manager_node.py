"""site_manager_node: the active site (map, tags, routes, charging point, docked pose), mapping."""

from __future__ import annotations

from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_srvs.srv import Trigger

from dharma_interfaces.msg import LocalizationStatus, SiteStatus, SiteTags
from dharma_interfaces.srv import (
    ListSites,
    LoadFile,
    LoadSite,
    SetChargingPoint,
    SetDockPose,
    StartMapping,
)
from dharma_mapping.core.config import SiteConfig
from dharma_mapping.core.session import Localization
from dharma_mapping.core.site_store import SiteStore, SiteSummary, surveyed, valid_name
from dharma_mapping.utils.calls import Caller
from dharma_mapping.utils.charging_point import ChargingPointService
from dharma_mapping.utils.conversions import grid_msg, localization, site_status, site_tags_msg
from dharma_mapping.utils.dock_pose import DockPoseService
from dharma_mapping.utils.mapping_services import MappingServices
from dharma_mapping.utils.tag_service import TagService
from dharma_utils.io import expand, write_text_atomic
from dharma_utils.ros import LATCHED, DharmaNode, run


class SiteManagerNode(
    ChargingPointService, DockPoseService, MappingServices, TagService, DharmaNode
):
    """Own the active site and every file of it; orchestrate mapping sessions."""

    def __init__(self, **kwargs):
        super().__init__('site_manager_node', **kwargs)
        self.config = self.declare_config(SiteConfig).value
        self.frames = self.declare_robot().value.frames
        self.store = SiteStore(self.config.sites_dir)
        self.state_file = expand(self.config.state_file)
        self.site = ''
        self.summary = SiteSummary('')
        self.mapping = False
        self.loc = Localization()
        self.frame_site = ''  # site whose frame the current localization was adopted for
        self.tags_pending = False
        self.message = 'no site loaded'
        self._last_status = None
        self._last_tags = None
        self.caller = Caller(self, self.config.service_timeout_sec)
        group = MutuallyExclusiveCallbackGroup()  # one site operation at a time
        self._map_pub = self.latched(OccupancyGrid, 'map')
        self._status_pub = self.latched(SiteStatus, 'site/status')
        self._tags_pub = self.latched(SiteTags, 'site/tags')
        self.create_subscription(OccupancyGrid, 'mapping/grid', self._on_grid, LATCHED)
        self.create_subscription(
            LocalizationStatus, 'localization/status', self._on_localization, LATCHED
        )
        self.clients_ = self._make_clients()
        for srv_type, name, callback in (
            (ListSites, 'site/list', self._on_list),
            (LoadSite, 'site/load', self._on_load),
            (StartMapping, 'mapping/start', self._on_mapping_start),
            (Trigger, 'mapping/stop', self._on_mapping_stop),
            (Trigger, 'mapping/save', self._on_mapping_save),
            (SetChargingPoint, 'site/set_charging_point', self._on_set_charging_point),
            (SetDockPose, 'site/set_dock_pose', self._on_set_dock_pose),
            (Trigger, 'site/clear_dock_pose', self._on_clear_dock_pose),
        ):
            self.create_service(srv_type, name, callback, callback_group=group)
        self.tag_services(group)  # site/declare_tag, site/edit_tag, site/delete_tag
        self._startup = self.every(0.1, self._on_startup, group=group)
        self._auto_mapping = None
        self.every(self.config.refresh_sec, self._refresh, group=group)
        self.publish_tags()
        self.publish_status(force=True)
        self.log.info('site manager ready', sites_dir=self.store.root)

    def _make_clients(self) -> dict:
        client = self.caller.client
        return {
            'load_tags': client(LoadFile, 'localization/load_tags'),
            'assume_origin': client(Trigger, 'localization/assume_origin'),
            'reset': client(Trigger, 'localization/reset'),
            'localize': client(Trigger, 'localization/start'),
            'mapper_start': client(StartMapping, 'grid_mapper/start'),
            'mapper_stop': client(Trigger, 'grid_mapper/stop'),
            'mapper_save': client(LoadSite, 'grid_mapper/save'),
            'mapper_load': client(LoadSite, 'grid_mapper/load'),
        }

    # ------------------------------------------------------------------ site state

    def remember(self, site: str):
        """Store the active site for the next start."""
        try:
            write_text_atomic(self.state_file, site + '\n')
        except OSError as error:
            self.log.warning('cannot remember the site', path=self.state_file, error=str(error))

    def remembered(self) -> str:
        """Return the site of the last run, or ''."""
        try:
            with open(self.state_file, encoding='utf-8') as f:
                site = f.read().strip()
        except OSError:
            return ''
        return site if valid_name(site) else ''

    def hand_tags(self, create: bool) -> tuple[bool, str]:
        """Give localization the active site's tags file; retried later when it is absent."""
        path = self.store.layout(self.site).tags
        result = self.caller.call(
            self.clients_['load_tags'], LoadFile.Request(path=path, create=create)
        )
        self.tags_pending = result.unavailable or (not result.ok and not create)
        return result.ok, result.message

    def activate(self, site: str, reset_localization: bool) -> list[str]:
        """Make site active (map, fiducials, routes, tags handed over); return notes."""
        self.summary = self.store.summary(site)
        notes = list(self.summary.problems)
        for problem in notes:
            self.log.warning('site file problem', site=site, problem=problem)
        changed = site != self.site
        self.site = site
        if changed:
            self.remember(site)
        if site != self.frame_site:
            self.frame_site = ''
        if reset_localization and changed:
            result = self.caller.call(self.clients_['reset'], Trigger.Request())
            if result.ok:
                self.loc = Localization()  # the latched status follows a moment later
            else:
                notes.append(f'localization not reset: {result.message}')
        self.message = f'loading {site}'
        ok, message = self.hand_tags(create=False)
        if not ok:
            notes.append(f'tags not loaded yet: {message}')
        self.publish_site()
        return notes

    def site_message(self, verb: str, notes: list[str]) -> str:
        """Log, store and return the outcome of a site change."""
        s = self.summary
        message = f'{verb} {self.site}: {"map" if s.map is not None else "no map yet"}'
        message += f', {s.tags} tags, {len(s.routes)} routes'
        if s.charging_point is not None:
            message += ', charging point'
        if s.dock_pose is not None:
            message += ', docked pose'
        if notes:
            message += ' (' + '; '.join(notes) + ')'
        self.message = message
        self.log.info(message)
        self.publish_status(force=True)
        return message

    # ------------------------------------------------------------------ publishing

    def publish_site(self):
        """Publish the site map (unless mapping), the declared tags and the status."""
        if not self.mapping:
            stamp = self.get_clock().now().to_msg()
            self._map_pub.publish(grid_msg(self.summary.map, self.frames.map, stamp))
        self.publish_tags()
        self.publish_status(force=True)

    def publish_tags(self):
        """Publish site/tags when the site or its declared tags changed."""
        values = (self.site, tuple(self.summary.declared))
        if values == self._last_tags:
            return
        self._last_tags = values
        stamp = self.get_clock().now().to_msg()
        self._tags_pub.publish(site_tags_msg(self.site, self.summary.declared, stamp))

    def publish_status(self, force: bool = False):
        """Publish site/status when it changed (or always with force)."""
        s, sites = self.summary, tuple(self.store.list_sites())
        values = (self.site, sites, s.map is not None, self.mapping, s.tags, len(s.routes),
                  self.message, s.charging_point, s.dock_pose)  # fmt: skip
        if values == self._last_status and not force:
            return
        self._last_status = values
        stamp = self.get_clock().now().to_msg()
        self._status_pub.publish(
            site_status(self.site, s, sites, self.mapping, self.message, stamp)
        )

    # ------------------------------------------------------------------ timers, inputs

    def _on_startup(self):
        """Load the site of the parameter or of the last run, once the executor spins."""
        self._startup.cancel()
        if self.config.start_mapping and self._start_mapping_soon():
            return
        site = self.config.site.strip() or self.remembered()
        if not site:
            self.log.info('no site yet: mapping/start creates one')
            return
        if not self.store.exists(site):
            self.message = f'site {site!r} not found in {self.store.root}'
            self.log.warning(self.message)
            self.publish_status(force=True)
            return
        self.site_message('loaded', self.activate(site, reset_localization=False))

    def _start_mapping_soon(self) -> bool:
        """Map the launch site at start (mapping mode); False when it is not a new site."""
        site = self.config.site.strip()
        if not valid_name(site) or self.store.has_content(site):
            self.log.warning(
                'start_mapping: not a new site, loading it instead '
                '(mapping/start continues or resets an existing site)',
                site=site,
            )
            return False
        self._auto_mapping = self.every(1.0, self._auto_start)
        return True

    def _auto_start(self):
        needed = ('load_tags', 'assume_origin', 'mapper_start')
        if not all(self.clients_[n].service_is_ready() for n in needed):
            return
        self._auto_mapping.cancel()
        request = StartMapping.Request(site=self.config.site.strip(), reset=True)
        result = self._on_mapping_start(request, StartMapping.Response())
        (self.log.info if result.success else self.log.error)(f'start_mapping: {result.message}')

    def _refresh(self):
        """Retry the tags handover; republish the tags and the status when files changed."""
        if self.tags_pending and self.site and self.clients_['load_tags'].service_is_ready():
            ok, message = self.hand_tags(create=False)
            if ok:
                self.log.info('tags handed to localization', site=self.site, result=message)
        if self.site:
            self.summary.routes = self.store.routes(self.site)
            self._refresh_tags()
            self._refresh_point()
            self._refresh_dock()
        self.publish_tags()
        self.publish_status()

    def _refresh_tags(self):
        """Follow tags.json: log and note changed problems; an unreadable file keeps the tags."""
        s = self.summary
        declared, problems = self.store.tag_problems(self.site)
        if problems and not declared and s.declared:
            declared = s.declared  # e.g. an editor saving in place, caught midway
            problems = [*problems, 'tags.json not readable: the last declarations stay']
        s.tags, s.declared = surveyed(declared), declared
        if problems == s.tag_problems:
            return
        for problem in problems:
            self.log.warning('site tag problem', site=self.site, problem=problem)
        others = [p for p in s.problems if p not in s.tag_problems]
        s.problems, s.tag_problems = others + problems, problems
        self.site_message('tags changed in', s.problems)

    def _on_grid(self, msg: OccupancyGrid):
        """Relay the live grid to map while mapping."""
        if self.mapping:
            self._map_pub.publish(msg)

    def _on_localization(self, msg: LocalizationStatus):
        self.loc = localization(msg)
        if not self.loc.localized:
            self.frame_site = ''  # the frame adopted for a new site is gone

    # ------------------------------------------------------------------ site services

    def _on_list(self, _request, response):
        response.sites = self.store.list_sites()
        response.active = self.site
        return response

    def _on_load(self, request, response):
        """Service: make a site active (another site resets localization)."""
        site = request.site.strip()
        if self.mapping:
            response.success, response.message = False, 'mapping: call mapping/stop first'
        elif not self.store.exists(site):
            response.success, response.message = False, f'no site {site!r}'
        else:
            notes = self.activate(site, reset_localization=True)
            response.success, response.message = True, self.site_message('loaded', notes)
        return response


def main(args=None):
    """Run site_manager_node (service calls to other nodes need the extra threads)."""
    run(SiteManagerNode, threads=4, args=args)


if __name__ == '__main__':
    main()
