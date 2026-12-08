"""A bridge node on a local UDP port, a fake stack around it and a handheld socket."""

from __future__ import annotations

import contextlib
import os
import socket

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState

from dharma_bridge.bridge_node import BridgeNode
from dharma_bridge.core.elements import decode_json
from dharma_bridge.core.handheld import Handheld
from dharma_bridge.core.types import TypeId
from dharma_interfaces.msg import (
    ControlStatus,
    HealthStatus,
    LocalizationStatus,
    NavigationStatus,
    TripStatus,
)
from dharma_interfaces.srv import SetMode
from dharma_utils.ros import COMMAND, LATCHED, SENSOR
from dharma_utils.testing import Collector, Spinner, wait_for

KEY_HEX = '5c1e0b1f6d0a4c27a3f1e98d2b74c6509e8f7a6b5c4d3e2f1a0b9c8d7e6f5a4b'
KEY = bytes.fromhex(KEY_HEX)
PASSWORD = 'secret'
LAST_ROUTE = 'last_route'  # the path loader's remember file, in the test's tmp_path


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(('127.0.0.1', 0))
        return probe.getsockname()[1]


def write_secret(path, text: str, mode: int = 0o600) -> str:
    path.write_text(text)
    os.chmod(path, mode)
    return str(path)


def secret_params(tmp_path) -> list:
    return [
        Parameter('link.key_file', value=write_secret(tmp_path / 'key', KEY_HEX)),
        Parameter('link.password_file', value=write_secret(tmp_path / 'pw', PASSWORD)),
    ]


class StackHelper:
    """The fake stack's node, refusing new entities while an executor spins it (Foxy segfaults)."""

    GUARDED = ('create_publisher', 'create_subscription', 'create_service', 'create_client')
    GUARDED += ('create_timer',)

    def __init__(self, node):
        self.node = node
        self.spinning = False

    def __getattr__(self, name: str):
        if self.spinning and name in self.GUARDED:
            raise RuntimeError('create stack entities inside rig.paused()')
        return getattr(self.node, name)


class Rig:
    """The bridge in namespace /<name>, a fake stack publishing its inputs, one handheld socket."""

    def __init__(self, name: str, tmp_path, overrides=()):
        self.ns = f'/{name}'
        self.port = free_port()
        params = [
            *secret_params(tmp_path),
            Parameter('link.port', value=self.port),
            Parameter('link.bind_address', value='127.0.0.1'),
            Parameter('link.robot_name', value='R1'),
            Parameter('link.robot_kind', value='go2'),
            Parameter('robot.limits.max_vx', value=1.0),
            Parameter('robot.limits.max_vy', value=0.5),
            Parameter('robot.limits.max_wz', value=1.5),
            Parameter('commands.sites_dir', value=str(tmp_path / 'sites')),
            Parameter('commands.loaded_route_file', value=str(tmp_path / LAST_ROUTE)),
            *overrides,
        ]
        self.node = BridgeNode(namespace=self.ns, parameter_overrides=params)
        self.helper = StackHelper(rclpy.create_node(f'{name}_stack', namespace=self.ns))
        h = self.helper
        self.control = h.create_publisher(ControlStatus, 'control/status', LATCHED)
        self.nav = h.create_publisher(NavigationStatus, 'navigation/status', LATCHED)
        self.localization = h.create_publisher(LocalizationStatus, 'localization/status', LATCHED)
        self.health = h.create_publisher(HealthStatus, 'health/status', LATCHED)
        self.trip = h.create_publisher(TripStatus, 'odometry/trip', LATCHED)
        self.battery = h.create_publisher(BatteryState, 'battery', SENSOR)
        self.cmd = h.create_publisher(Twist, 'cmd_vel', COMMAND)
        self.remote_cmd = Collector(h, Twist, 'control/remote/handheld/cmd_vel', COMMAND)
        self._spin([self.node, h.node])
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.settimeout(0.05)
        self.address = self.sock.getsockname()

    def _spin(self, nodes):
        self.executor = SingleThreadedExecutor()
        for node in nodes:
            self.executor.add_node(node)
        self.spinner = Spinner(self.executor)
        self.helper.spinning = True

    @contextlib.contextmanager
    def paused(self):
        """Stop spinning while the test adds stack entities, then spin again."""
        nodes = list(self.executor.get_nodes())
        self.spinner.stop()
        self.helper.spinning = False
        try:
            yield
        finally:
            self._spin(nodes)

    def send(self, data: bytes):
        self.sock.sendto(data, ('127.0.0.1', self.port))

    def receive(self, timeout: float = 1.0, until=None) -> list:
        """Return the datagrams that arrive within timeout (or until until(datagrams))."""
        out = []

        def poll() -> bool:
            with contextlib.suppress(socket.timeout):
                out.append(self.sock.recv(65535))
            return until is not None and until(out)

        wait_for(poll, timeout, period=0.0)
        return out

    def handheld(self) -> Handheld:
        return Handheld(KEY, self.address)

    def connect(self, name: str = 'pad', password: str = PASSWORD):
        """Return (handheld, welcome object) after a handshake and a session open."""
        pad = self.handheld()
        self.send(pad.startdt())
        replies = self.receive(until=bool)
        assert replies and pad.accept(replies[0]), 'no handshake answer'
        self.send(pad.session_open(password, name))
        welcome = self.expect(pad, TypeId.C_SO_NA_1)
        return pad, decode_json(welcome.element)

    def expect(self, pad: Handheld, kind: int, timeout: float = 2.0, where=None):
        """Return the first ASDU of type kind (and matching where) the robot sends."""
        found = []

        def hit(datagrams) -> bool:
            while datagrams:
                asdu = pad.open(datagrams.pop(0))
                wanted = asdu is not None and asdu != 'stop' and asdu.type == kind
                if wanted and (where is None or where(asdu)):
                    found.append(asdu)
                    return True
            return False

        self.receive(timeout, until=hit)
        assert found, f'no ASDU of type {kind}'
        return found[0]

    def result(self, pad: Handheld, cid: int, timeout: float = 3.0):
        """Return the termination of command cid (its confirmation is skipped)."""
        from dharma_bridge.core.types import Cause

        def done(asdu) -> bool:
            return asdu.code == Cause.ACTIVATION_TERM and decode_json(asdu.element)['id'] == cid

        return self.expect(pad, TypeId.C_NC_NA_1, timeout, done)

    def state(self, pad: Handheld, where=None, timeout: float = 2.0) -> dict:
        """Return the first state object (matching where) the robot sends."""
        test = None if where is None else (lambda a: where(decode_json(a.element)))
        return decode_json(self.expect(pad, TypeId.M_RS_NA_1, timeout, test).element)

    def close(self):
        self.spinner.stop()
        self.sock.close()
        self.node.destroy_node()
        self.helper.destroy_node()


class FakeMux:
    """The control mux as the bridge sees it: control/status at 2 Hz, the e-stop inputs."""

    def __init__(self, rig: Rig, on_request: bool = True, engage: bool = True):
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        from dharma_utils.ros import EVENTS

        self.rig = rig
        self.on_request, self.engage = on_request, engage
        self.mode, self.source, self.armed = ControlStatus.MODE_AUTO, '', True
        self.reasons: list = []
        self.requests: list = []
        self.engage_calls = 0
        self.release_calls = 0
        self.set_modes: list = []
        self.sources = ('handheld', 'dashboard')
        h = rig.helper
        with rig.paused():
            h.create_subscription(String, 'control/estop_request', self._on_request, EVENTS)
            h.create_service(Trigger, 'control/estop/engage', self._on_engage)
            h.create_service(SetMode, 'control/set_mode', self._on_set_mode)
            h.create_service(Trigger, 'control/estop/release', self._on_release)
            self._timer = h.create_timer(0.5, self.publish)
        self.publish()

    def publish(self):
        self.rig.control.publish(
            ControlStatus(
                mode=self.mode,
                remote_source=self.source,
                estop=bool(self.reasons),
                estop_reasons=list(self.reasons),
                armed=self.armed and not self.reasons,
                field=ControlStatus.FIELD_CLEAR,
            )
        )

    def _on_request(self, msg):
        self.requests.append(msg.data)
        if self.on_request and msg.data not in self.reasons:
            self.reasons.append(msg.data)
            self.publish()

    def _on_set_mode(self, request, response):
        self.set_modes.append((request.mode, request.source))
        if request.mode == 'auto':
            self.mode, self.source = ControlStatus.MODE_AUTO, ''
        elif request.mode == 'remote' and request.source in self.sources:
            self.mode, self.source, self.armed = ControlStatus.MODE_REMOTE, request.source, False
        else:
            response.success, response.message = False, 'refused'
            return response
        self.publish()
        response.success, response.message = True, f'mode {request.mode}'
        return response

    def _on_release(self, _request, response):
        self.release_calls += 1
        self.reasons.clear()
        self.armed = False
        self.publish()
        response.success, response.message = True, 'e-stop released'
        return response

    def _on_engage(self, _request, response):
        self.engage_calls += 1
        if self.engage and 'service' not in self.reasons:
            self.reasons.append('service')
            self.publish()
        response.success = self.engage
        return response


class FakeNavigation:
    """navigation/* Trigger services that record their calls."""

    NAMES = ('start', 'stop', 'pause', 'resume')

    def __init__(self, rig: Rig, names=NAMES):
        from std_srvs.srv import Trigger

        self.calls: list = []
        with rig.paused():
            for name in names:
                rig.helper.create_service(Trigger, f'navigation/{name}', self._answer(name))

    def _answer(self, name: str):
        def answer(_request, response):
            self.calls.append(name)
            response.success, response.message = True, name
            return response

        return answer


class FakeRoutes:
    """Route recorder, path loader and site status as the bridge sees them."""

    def __init__(
        self, rig: Rig, tmp_path, site: str = 'yard', remember: bool = True, loader: bool = True
    ):
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        from dharma_interfaces.msg import SiteStatus, WaypointPath
        from dharma_interfaces.srv import LoadPath, MarkStopPoint
        from dharma_utils.ros import EVENTS

        self.rig, self.sites = rig, tmp_path / 'sites'
        self.routes = self.sites / site / 'routes'
        self.routes.mkdir(parents=True, exist_ok=True)
        self.remember_file = tmp_path / LAST_ROUTE if remember else None
        self.calls: list = []
        self.recording = False
        h = rig.helper
        with rig.paused():
            self.site_pub = h.create_publisher(SiteStatus, 'site/status', LATCHED)
            self.saved_pub = h.create_publisher(String, 'route/saved', EVENTS)
            self.waypoints_pub = h.create_publisher(WaypointPath, 'navigation/waypoints', LATCHED)
            h.create_service(Trigger, 'route/start', self._on_start)
            h.create_service(Trigger, 'route/stop', self._on_stop)
            h.create_service(MarkStopPoint, 'route/mark_stop_point', self._on_mark)
            if loader:  # else no path loader, or the test's own
                h.create_service(LoadPath, 'navigation/load_path', self._on_load)
        self.site(site)

    def site(self, name: str):
        from dharma_interfaces.msg import SiteStatus

        self.site_pub.publish(SiteStatus(site=name, sites=[name] if name else []))

    def write(self, name: str, rows, mtime: float = 0.0):
        path = self.routes / name
        path.write_text(
            'x,y,yaw_deg,dwell_sec\n' + ''.join(f'{x},{y},0,{d}\n' for x, y, d in rows)
        )
        if mtime:
            os.utime(path, (mtime, mtime))

    def waypoints(self, rows):
        from dharma_interfaces.msg import Waypoint, WaypointPath

        points = [Waypoint(x=float(x), y=float(y), dwell_sec=float(d)) for x, y, d in rows]
        self.waypoints_pub.publish(WaypointPath(waypoints=points))

    def _on_start(self, _request, response):
        self.calls.append(('start',))
        self.recording = True
        response.success, response.message = True, f'recording {self.routes / "x.csv"}'
        return response

    def _on_stop(self, _request, response):
        from std_msgs.msg import String

        self.calls.append(('stop',))
        response.success = self.recording
        response.message = '12 waypoints, 1 stop points' if self.recording else 'not recording'
        if self.recording:
            self.saved_pub.publish(String(data=str(self.routes / 'x.csv')))
        self.recording = False
        return response

    def _on_mark(self, request, response):
        self.calls.append(('mark', round(request.dwell_sec, 3)))
        response.success, response.message = self.recording, 'stop point 1'
        return response

    def load_elsewhere(self, name: str):
        """Load a route of the site through another client: the remember file names it."""
        self.remember_file.write_text(f'{os.path.realpath(self.routes / name)}\n')

    def _on_load(self, request, response):
        self.calls.append(('load', request.path))
        if self.remember_file is not None:
            self.remember_file.write_text(f'{os.path.realpath(self.sites / request.path)}\n')
        response.success, response.message = True, f'{request.path}: 3 -> 3 points, 1 stops'
        return response
