"""A site manager as the bridge sees it, and a bridge rig with everything the busy rule reads."""

from __future__ import annotations

import time

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.parameter import Parameter
from rclpy.task import Future
from rig import PASSWORD, FakeMux, FakeRoutes, Rig
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.types import TypeId
from dharma_interfaces.msg import ControlStatus, MappingStatus, NavigationStatus, SiteStatus
from dharma_interfaces.srv import LoadSite, StartMapping
from dharma_utils.ros import LATCHED
from dharma_utils.testing import wait_for

SERVICES = (
    'site/load',
    'mapping/start',
    'mapping/save',
    'mapping/stop',
    'localization/assume_origin',
    'localization/record_tags',
)
RULE = 'site must be a site name: a-z 0-9 _ -, 1-48, starting with a-z or 0-9'


class DockingMux(FakeMux):
    """The fake mux, which can also report a docking source in control/status."""

    docking = ''

    def publish(self):
        self.rig.control.publish(
            ControlStatus(
                mode=self.mode,
                remote_source=self.source,
                estop=bool(self.reasons),
                estop_reasons=list(self.reasons),
                armed=self.armed and not self.reasons,
                field=ControlStatus.FIELD_CLEAR,
                docking_source=self.docking,
            )
        )


class FakeSiteManager:
    """site_manager_node (and localization's start point) on disk under root, held at will."""

    def __init__(self, rig: Rig, root, active='mall_a', sites=('mall_a', 'mall_b'), **options):
        self.rig, self.root = rig, root
        for site in sites:
            (root / site / 'routes').mkdir(parents=True, exist_ok=True)
            if site in options.get('mapped', ('mall_a',)):
                (root / site / 'map.yaml').write_text('image: map.pgm\n')
        self.active, self.mapping = active, False
        self.calls: list = []
        self.answers: dict = {}  # service -> (success, message); message None: the usual one
        self.held: dict = {}  # service -> the Future its calls await
        table = {
            'site/load': (LoadSite, self._on_load),
            'mapping/start': (StartMapping, self._on_start),
            'mapping/save': (Trigger, self._on_save),
            'mapping/stop': (Trigger, self._on_stop),
            'localization/assume_origin': (
                Trigger,
                self._on_trigger('localization/assume_origin'),
            ),
            'localization/record_tags': (Trigger, self._on_trigger('localization/record_tags')),
        }
        h = rig.helper
        with rig.paused():
            self.status_pub = options.get('status') or h.create_publisher(
                SiteStatus, 'site/status', LATCHED
            )
            self.mapping_pub = h.create_publisher(MappingStatus, 'mapping/status', LATCHED)
            group = ReentrantCallbackGroup()  # a held answer must not hold the others back
            for name in options.get('services', SERVICES):
                srv_type, callback = table[name]
                h.create_service(srv_type, name, callback, callback_group=group)
        self.publish()

    def publish(self):
        sites = sorted(p.name for p in self.root.iterdir() if p.is_dir() and p.name[0] != '.')
        message = f'mapping {self.active}' if self.mapping else f'loaded {self.active}'
        self.status_pub.publish(
            SiteStatus(site=self.active, sites=sites, mapping=self.mapping, message=message)
        )

    def figures(self, site: str, scans: int, rejected: int, area: float, active: bool = True):
        self.mapping_pub.publish(
            MappingStatus(
                active=active, site=site, scans=scans, rejected=rejected, known_area_m2=area
            )
        )

    def hold(self, name: str):
        """Keep the answers of name back until release(name)."""
        self.held[name] = Future()

    def release(self, name: str):
        self.held.pop(name).set_result(True)

    async def _take(self, name: str, *request) -> tuple:
        """Note the call, wait while held; return its answer (success, message or None)."""
        self.calls.append((name, *request))
        future = self.held.get(name)
        if future is not None:
            await future
        return self.answers.get(name, (True, None))

    async def _on_load(self, request, response):
        ok, message = await self._take('site/load', request.site)
        if ok:
            self.active, self.mapping = request.site, False
            self.publish()
        response.success = ok
        response.message = message or f'loaded {request.site}: map, 0 tags, 0 routes'
        return response

    async def _on_start(self, request, response):
        ok, message = await self._take('mapping/start', request.site, request.reset)
        if ok:
            (self.root / request.site / 'routes').mkdir(parents=True, exist_ok=True)
            self.active, self.mapping = request.site, True
            self.publish()
        response.success = ok
        response.message = message or f'mapping {request.site}: no map yet, 0 tags, 0 routes'
        return response

    async def _on_save(self, _request, response):
        ok, message = await self._take('mapping/save')
        saved = self.root / self.active / 'map.yaml'
        response.success = ok
        response.message = message or f'saved {saved}: 10x10, 12 m2'
        return response

    async def _on_stop(self, _request, response):
        ok, message = await self._take('mapping/stop')
        was = self.mapping
        if ok:
            self.mapping = False
            self.publish()
        response.success = ok
        response.message = message or ('mapping stopped' if was else 'not mapping')
        return response

    def _on_trigger(self, name: str):
        async def answer(_request, response):
            ok, message = await self._take(name)
            response.success, response.message = ok, message or f'{name} done'
            return response

        return answer


class SiteStack:
    """A bridge with the mux, the driver's charge_state, a site manager and route services."""

    def __init__(self, name: str, tmp_path, manager: bool = True, routes: bool = False, **options):
        self.rig = Rig(
            name,
            tmp_path,
            [
                Parameter('robot.driver.namespace', value=f'{name}_dog'),
                Parameter('drive.charge_state_topic', value='charge_state'),
                Parameter('commands.loaded_route_file', value=str(tmp_path / 'last_route')),
                *options.get('params', ()),
            ],
        )
        with self.rig.paused():
            topic = f'/{name}_dog/charge_state'
            self.charge_pub = self.rig.helper.create_publisher(String, topic, LATCHED)
        self.mux = DockingMux(self.rig)
        self.sites = self.rig.node._commands.sites
        self.routes = (
            FakeRoutes(self.rig, tmp_path, options.get('active', 'mall_a')) if routes else None
        )
        self.manager = None
        if manager:
            status = self.routes.site_pub if routes else None
            self.manager = FakeSiteManager(self.rig, tmp_path / 'sites', status=status, **options)
            assert wait_for(lambda: self.sites.site == self.manager.active, 3.0)

    def connect(self):
        return self.rig.connect()[0]

    def run(self, pad, cid: int, name: str, args=None, timeout: float = 3.0) -> dict:
        self.rig.send(pad.command(cid, name, args))
        done = self.rig.result(pad, cid, timeout)
        return {'ok': not done.negative, **decode_json(done.element)}

    def navigation(self, state: str):
        """Publish navigation/status in state (FOLLOWING, ...); return once the bridge has it."""
        self.rig.nav.publish(NavigationStatus(state=getattr(NavigationStatus, state), count=10))
        inputs = self.rig.node._inputs
        assert wait_for(lambda: inputs.nav is not None and inputs.nav.state == state, 2.0)

    def charge(self, state: str):
        self.charge_pub.publish(String(data=state))
        assert wait_for(lambda: self.rig.node._inputs.charge == state, 2.0)

    def close(self):
        self.rig.close()


def reconnect(stack):
    """Return a new session of the handheld, back after a Wi-Fi drop: the live one ends."""
    rig, agreed = stack.rig, []
    pad = rig.handheld()
    time.sleep(0.3)  # past the link's gap between two handshakes of one address
    rig.send(pad.startdt())

    def handshake(datagrams) -> bool:  # the old session's state keeps coming meanwhile
        agreed.extend(d for d in datagrams if pad.accept(d))
        datagrams.clear()
        return bool(agreed)

    rig.receive(2.0, until=handshake)
    assert agreed, 'no handshake answer'
    rig.send(pad.session_open(PASSWORD))
    rig.expect(pad, TypeId.C_SO_NA_1)
    return pad
