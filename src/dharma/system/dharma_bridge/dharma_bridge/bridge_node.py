"""bridge_node: the robot side of the handheld teleop protocol v2, one remote source of the mux."""

from __future__ import annotations

import json
import time

from dharma_bridge import __version__
from dharma_bridge.core.asdu import Asdu
from dharma_bridge.core.commands import parse_command
from dharma_bridge.core.config import BridgeConfig
from dharma_bridge.core.drive import Drive
from dharma_bridge.core.elements import decode_time, decode_triple, encode_json, encode_time
from dharma_bridge.core.link import Ended, Link, Message, Opened, Refused
from dharma_bridge.core.load import LoadReader
from dharma_bridge.core.lock import Lock
from dharma_bridge.core.secrets import read_key, read_password, read_secret
from dharma_bridge.core.state import beacon_json, state_json, welcome_json
from dharma_bridge.core.types import Cause, TypeId
from dharma_bridge.ingress import Handlers, Ingress
from dharma_bridge.utils.commands import Commands
from dharma_bridge.utils.inputs import Inputs
from dharma_bridge.utils.load import LoadSampler
from dharma_bridge.utils.plan import PlanStream
from dharma_bridge.utils.streams import Streams
from dharma_bridge.utils.udp import Udp
from dharma_utils.robot import Driver
from dharma_utils.ros import DharmaNode, run

DRAIN_PERIOD_SEC = 0.01  # housekeeping; the socket too while no ingress thread reads it
DENIED_GAP_SEC = 1.0  # at most one v1 'denied' per second and address


class BridgeNode(DharmaNode):
    """Serve one handheld session over UDP and report the robot's state to it."""

    def __init__(self, **kwargs):
        super().__init__('bridge_node', **kwargs)
        self.lock = Lock()  # link, drive and commands: the executor and the ingress (first)
        self._robot = self.declare_robot().value
        config = self.declare_config(BridgeConfig)
        self._cfg = config.value
        link_cfg, drive_cfg = self._cfg.link, self._cfg.drive
        self._link = Link(
            read_key(link_cfg.key_file),
            read_password(link_cfg.password_file),
            station=link_cfg.station_address,
            session_timeout_sec=link_cfg.session_timeout_sec,
            busy_window_sec=link_cfg.busy_window_sec,
            waiting_max=link_cfg.handshake_waiting_max,
            patience_sec=link_cfg.handshake_patience_sec,
            reorder_grace_sec=drive_cfg.reorder_grace_sec,
        )
        video = self._cfg.video
        token = read_secret(video.password_file, 'video password') if video.password_file else ''
        lim = self._robot.limits
        self._limits = (lim.max_vx, lim.max_vy if self._robot.can_strafe else 0.0, lim.max_wz)
        self._drive = Drive(
            drive_cfg.source, self._limits, drive_cfg.joy_timeout_sec, drive_cfg.status_timeout_sec
        )
        self._name = link_cfg.robot_name or self._robot.name
        self._seq = 0
        self._denied: dict = {}
        charge_topic = Driver.resolve(self._robot.driver.namespace, drive_cfg.charge_state_topic)
        self._inputs = Inputs(self, self._drive, self._robot.frames, charge_topic)
        self._commands = Commands(
            self, self._link, self._inputs, self._drive, self._cfg, self._robot.driver.namespace
        )
        self._streams = Streams(self, self._link, self._cfg, self._robot, token, self.flush)
        self._plan = PlanStream(self, self._streams.send, self._robot.frames.map)
        self._udp = Udp(link_cfg.bind_address, link_cfg.port)
        on = Handlers(
            self._on_events, self._on_message, self._on_stick, self._on_clear_text, self.flush,
            lambda: self._deferred.trigger(),  # noqa: PLW0108  the guard condition comes next
            self._commands.stop_calls_driver,
        )  # fmt: skip
        threaded, joy_sec = link_cfg.ingress_thread, drive_cfg.joy_timeout_sec
        self._ingress = Ingress(self._udp, self._link, self.lock, on, self.log, threaded, joy_sec)
        self._deferred = self.create_guard_condition(self.guarded(self._ingress.run_deferred))
        telemetry = self._cfg.telemetry
        reader = LoadReader(thermal_zones=telemetry.load_thermal_zones)
        self._load = LoadSampler(self, telemetry.load_period_sec, self._in_session, reader)
        config.on_change(self._on_config)
        self.every(DRAIN_PERIOD_SEC, self._drain, steady=True)
        self.every(1.0 / telemetry.state_hz, self._send_state, steady=True)
        self.add_shutdown_hook(self._shutdown)
        self._ingress.start()
        self.log.info(
            'bridge ready',
            port=self._udp.port,
            ingress='thread' if threaded else 'timer',
            station=link_cfg.station_address,
            source=drive_cfg.source,
            discovery=link_cfg.discovery,
            robot_commands=','.join(self._commands.robot.names),
            cameras=','.join(self._streams.cameras),
            lidar=self._streams.topic,
            thermal_zones=','.join(reader.zone_types),
            charge_state=charge_topic,
        )

    def _on_config(self, old: BridgeConfig, new: BridgeConfig):
        """Take a live change: telemetry.load_period_sec is the only live parameter."""
        self._cfg = new
        period = new.telemetry.load_period_sec
        if period != old.telemetry.load_period_sec:
            self._load.period(period)
            self.log.info('computer load period changed', period_sec=period)

    def guarded(self, callback):
        """Return callback with its exceptions logged instead of raised."""

        def call(*args):
            try:
                callback(*args)
            except Exception:
                self.log.exception(f'{callback.__name__} failed', throttle=5.0)

        return call

    def locked(self, callback):
        """Return guarded(callback) run under the lock: for callbacks that change shared state."""
        call = self.guarded(callback)

        def hold(*args):
            with self.lock:
                call(*args)

        return hold

    # socket -------------------------------------------------------------------------------

    def _drain(self):  # housekeeping, and the socket while no ingress thread reads it
        with self.lock:
            now = time.monotonic()  # after the lock: a stick handled before is never newer
            try:
                self._ingress.tick(now)
                self._on_events(self._link.tick(now))
            finally:
                zero = self._drive.tick(now)  # the errors above and the commands' never skip it
                if zero is not None:
                    self._commands.drive(zero)
            self._commands.tick(now)
            self.flush()
            self._ingress.report(now)

    def flush(self):
        """Send what the link has sealed (under the lock)."""
        for data, address, tos in self._link.take():
            self._udp.send(data, address, tos)

    def _on_clear_text(self, data: bytes, address: tuple, now: float):
        """Answer discovery; a v1 hello is told 'denied' (v2 only), at most once a second."""
        try:
            kind = json.loads(data).get('t')
        except (ValueError, AttributeError):
            return
        if kind == 'discover' and self._cfg.link.discovery:
            self._udp.send(encode_json(self._beacon()), address)
        elif kind == 'hello' and now - self._denied.get(address[0], -60.0) >= DENIED_GAP_SEC:
            self._denied = {a: t for a, t in self._denied.items() if now - t < DENIED_GAP_SEC}
            self._denied[address[0]] = now
            self._udp.send(b'{"t":"denied"}', address)

    def _beacon(self) -> dict:
        live = self._link.live
        control = self._inputs.control  # a stale status counts as none: auto
        own = self._drive.status_fresh(time.monotonic()) and control.mode == 'remote'
        own = own and control.remote_source == self._cfg.drive.source
        battery = self._inputs.battery.pct if self._inputs.battery else None
        return beacon_json(
            self._name,
            self._cfg.link.robot_kind,
            live.name if live else '',
            'remote' if own else 'auto',
            battery,
        )

    # session ------------------------------------------------------------------------------

    def _in_session(self) -> bool:
        return self._link.live is not None

    def _on_events(self, events: list):
        for event in events:
            if isinstance(event, Message):
                self._on_message(event)
            elif isinstance(event, Opened):
                self._on_opened(event)
            elif isinstance(event, Ended):
                self._on_ended(event)
            elif isinstance(event, Refused):
                self.log.warning(
                    'refused', address=event.address[0], reason=event.reason, throttle=1.0
                )

    def _on_opened(self, event: Opened):
        if event.fresh:
            self.log.info(
                'session opened', handheld=event.name, address=self._link.live.address[0]
            )
        self._send(TypeId.C_SO_NA_1, Cause.ACTIVATION_CON, encode_json(self._welcome()))
        self._streams.open(event.streams, event.fresh)
        if event.fresh:
            self._commands.routes.send_route(Cause.REQUEST)

    def _welcome(self) -> dict:
        return welcome_json(
            self._name,
            self._cfg.link.robot_kind,
            self._commands.offered(),
            self._commands.robot.names,
            self._limits,
            f'dharma_bridge {__version__}',
            cameras=self._streams.cameras,
            video=self._streams.video,
            layers=self._streams.offered,
            controller=self._inputs.controller,
        )

    def _on_ended(self, event: Ended):
        self._commands.drive(self._drive.end())  # one zero; the mux mode stays as it is
        self._streams.end()
        self.log.info('session ended', handheld=event.name, reason=event.reason)
        self._commands.reset()  # restores REMOTE obstacle avoidance when the session changed it

    def _on_message(self, event: Message):
        asdu = event.asdu
        if asdu.type == TypeId.C_JS_NA_1:
            self._on_stick(event)
        elif asdu.type == TypeId.C_TS_NA_1:
            ms = decode_time(asdu.element)
            if ms is not None:
                self._send(TypeId.C_TS_NA_1, Cause.ACTIVATION_CON, encode_time(ms))
        elif asdu.type == TypeId.C_NC_NA_1:
            command = parse_command(asdu.element)
            if command is not None:
                self._commands.on_command(command, time.monotonic())
        elif asdu.type == TypeId.C_SS_NA_1:
            self._streams.select(asdu.element)

    def _on_stick(self, event: Message) -> bool:
        """Publish the command of one joystick ASDU; False when it is dropped."""
        values = decode_triple(event.asdu.element)
        if values is None:
            return False
        cmd = self._drive.on_joystick(values, event.counter, time.monotonic(), live=True)
        if cmd is not None:
            self._commands.drive(cmd)
        return cmd is not None

    def _send(self, kind: int, cause: int, element: bytes):
        self._link.send(Asdu(kind, cause, ((0, element),)))

    # telemetry ----------------------------------------------------------------------------

    def _send_state(self):
        if self._link.live is None:
            return
        self._seq += 1
        snapshot = self._inputs.snapshot(
            self._seq,
            self._cfg.drive.source,
            load=self._load.latest,
            layers=self._streams.state(),
            **self._commands.state_parts(time.monotonic()),
        )
        element = encode_json(state_json(snapshot))  # the pose (TF) and the JSON outside the lock
        with self.lock:
            self._send(TypeId.M_RS_NA_1, Cause.PERIODIC, element)
            self.flush()

    def _shutdown(self):
        self._ingress.stop()
        with self.lock:
            self._on_events(self._link.end('shutdown', notify=True))
            self.flush()

    def destroy_node(self):
        """Stop the ingress, restore REMOTE avoidance, stop ffmpeg, close the socket, destroy."""
        self._ingress.stop()  # joined before the socket closes under it
        try:  # the shutdown hook restored it already unless the node is destroyed without them
            self._commands.avoidance.restore()
            self._commands.field_size.restore()
        except Exception:
            self.log.exception('remote obstacle avoidance not restored')
        self._streams.close()
        self._udp.close()
        self._load.close()
        return super().destroy_node()


def main(args=None):
    """Run the bridge."""
    run(BridgeNode, args=args)


if __name__ == '__main__':
    main()
