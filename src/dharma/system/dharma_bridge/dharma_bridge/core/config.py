"""Configuration of bridge_node: link, driving, telemetry, commands, video and lidar."""

from __future__ import annotations

from dataclasses import dataclass
import re

from dharma_bridge.core.load import THERMAL_ZONES
from dharma_utils.config import nested, param
from dharma_utils.io import SITES_DIR  # the stack's default, where dharma_mapping saves sites

MIN_LOAD_PERIOD_SEC = 0.5  # the computer's load is read at most twice a second
SERVICE_TOKEN = re.compile(r'[A-Za-z][A-Za-z0-9_]*')  # one name below the driver namespace
CAMERA_ID = re.compile(r'[A-Za-z0-9_-]+')  # the app's camera ids: front, rear, 360, ...
# a MediaMTX path as the app takes it (welcome.video): segments joined by '/'
MEDIA_PATH = re.compile(r'[A-Za-z0-9_.~-]+(/[A-Za-z0-9_.~-]+)*')
HOST_LABEL = re.compile(r'[A-Za-z0-9]([A-Za-z0-9-]*[A-Za-z0-9])?')


@dataclass(frozen=True)
class LinkConfig:
    """The UDP socket and the session rules; the secrets are files, never parameters."""

    port: int = param(9870, min=1, max=65535, live=False, doc='UDP port')
    bind_address: str = param('0.0.0.0', live=False, doc='address to listen on')
    station_address: int = param(
        1, min=1, max=65534, live=False, doc='common address of this robot'
    )
    key_file: str = param(
        '', live=False, doc='file with the 32-byte key as 64 hex digits, mode 0600 (required)'
    )
    password_file: str = param(
        '', live=False, doc='file with the session password, mode 0600 (required)'
    )
    session_timeout_sec: float = param(
        3.0, min=0.5, max=30.0, unit='s', live=False, doc='live session ends after this silence'
    )
    busy_window_sec: float = param(
        3.0, min=0.0, max=30.0, unit='s', live=False, doc='another handheld is told busy'
    )
    handshake_waiting_max: int = param(
        8, min=1, max=64, live=False, doc='handshakes kept waiting for their session open'
    )
    handshake_patience_sec: float = param(
        10.0, min=1.0, max=60.0, unit='s', live=False, doc='how long a handshake waits'
    )
    discovery: bool = param(True, live=False, doc='answer discovery broadcasts with a beacon')
    robot_name: str = param(
        '', live=False, doc='name in the beacon and welcome; empty: robot.name'
    )
    robot_kind: str = param('', live=False, doc='robot model the app shows; empty: none')
    ingress_thread: bool = param(
        True,
        live=False,
        doc='read datagrams on a thread as they arrive; false: every 10 ms on the node timer',
    )


@dataclass(frozen=True)
class DriveConfig:
    """The bridge as one remote source of the control mux."""

    source: str = param(
        'handheld', live=False, doc='remote source name; must be in the mux remote_sources'
    )
    joy_timeout_sec: float = param(
        0.3, min=0.05, max=2.0, unit='s', live=False, doc='one zero after this stick silence'
    )
    status_timeout_sec: float = param(
        1.5, min=0.5, max=10.0, unit='s', live=False, doc='control/status older: stale'
    )
    reorder_grace_sec: float = param(
        0.25, min=0.0, max=5.0, unit='s', live=False, doc='late APDUs taken this long'
    )
    preempt_sources: tuple[str, ...] = param(
        (), live=False, doc='remote sources the handheld may take the robot from'
    )
    charge_state_topic: str = param(
        '',
        live=False,
        doc="driver's charge_state, relative: under robot.driver.namespace; empty: not read",
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        if self.source in self.preempt_sources:
            return [f'preempt_sources: lists the own source {self.source!r}']
        return []


@dataclass(frozen=True)
class TelemetryConfig:
    """What the bridge sends without being asked."""

    state_hz: float = param(10.0, min=1.0, max=30.0, unit='Hz', live=False, doc='robot state')
    route_max_points: int = param(
        600, min=2, max=5000, live=False, doc='route points sent; stop points always kept'
    )
    load_period_sec: float = param(
        1.0,
        min=0.0,
        max=60.0,
        unit='s',
        doc="the computer's load in health is read this often in a session; 0: off, else >= 0.5",
    )  # live: not a safety value, the node takes a change at once
    load_thermal_zones: tuple[str, ...] = param(
        THERMAL_ZONES,
        live=False,
        doc='thermal zone types health.temp is read from (fnmatch, any case); others left out',
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        if 0.0 < self.load_period_sec < MIN_LOAD_PERIOD_SEC:
            return [f'load_period_sec: 0 (off) or at least {MIN_LOAD_PERIOD_SEC} s']
        return []


@dataclass(frozen=True)
class CommandConfig:
    """Named commands: where routes live, the loaded route, the follower, the mux, timeouts."""

    sites_dir: str = param(SITES_DIR, live=False, doc='one directory per site (routes)')
    loaded_route_file: str = param(
        '~/.dharma/last_route',
        live=False,
        doc="the path loader's remember_file, naming the loaded route (delete and rename keep it)",
    )
    follower_node: str = param(
        'path_follower_node', live=False, doc='node whose speed.cruise nav_speed sets'
    )
    mux_node: str = param(
        'control_mux_node',
        live=False,
        doc='control mux whose field.in_remote remote_avoidance sets',
    )
    call_timeout_sec: float = param(
        2.0, min=0.1, max=60.0, unit='s', live=False, doc='a service answer is awaited this long'
    )
    long_call_timeout_sec: float = param(
        65.0,
        min=1.0,
        max=85.0,
        unit='s',
        live=False,
        doc='the same for record_tags, which answers after its recording',
    )
    robot_commands: tuple[str, ...] = param(
        (),
        live=False,
        doc='driver std_srvs/Trigger services under robot.driver.namespace the app offers',
    )
    robot_call_timeout_sec: float = param(
        10.0,
        min=0.1,
        max=60.0,
        unit='s',
        live=False,
        doc='a robot_command answer of the driver is awaited this long',
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        return robot_command_problems(self.robot_commands)


def robot_command_problems(names) -> list[str]:
    """Return why the robot_commands list is not valid: names below the namespace, once each."""
    problems = [
        f'robot_commands: {name!r} is not one name (letters, digits, _; no slash)'
        for name in names
        if not SERVICE_TOKEN.fullmatch(name)
    ]
    twice = sorted({name for name in names if list(names).count(name) > 1})
    if twice:
        problems.append(f'robot_commands: listed twice: {twice}')
    return problems


@dataclass(frozen=True)
class VideoConfig:
    """The cameras on MediaMTX: WebRTC for the app, JPEG frames in the session as a fallback."""

    host: str = param(
        '', live=False, doc='MediaMTX address (IPv4 or host name); empty: no video, no camera'
    )
    cameras: tuple[str, ...] = param(
        (), live=False, doc='camera ids the app shows, the first one by default'
    )
    paths: tuple[str, ...] = param((), live=False, doc='MediaMTX path of each camera, in order')
    webrtc_port: int = param(8889, min=1, max=65535, live=False, doc='MediaMTX WebRTC port')
    rtsp_port: int = param(8554, min=1, max=65535, live=False, doc='MediaMTX RTSP port')
    user: str = param('', live=False, doc='MediaMTX read user; empty: no credentials needed')
    password_file: str = param('', live=False, doc='file with the password of user, mode 0600')
    jpeg_width: int = param(640, min=16, max=1920, unit='px', live=False, doc='JPEG frame width')
    jpeg_quality: int = param(
        8, min=2, max=31, live=False, doc='ffmpeg -q:v of the JPEG frames (2 best, 31 smallest)'
    )
    jpeg_max_fps: float = param(
        10.0, min=0.5, max=30.0, unit='Hz', live=False, doc='highest JPEG frame rate'
    )
    ffmpeg_cpus: tuple[int, ...] = param(
        (), min=0, max=1023, live=False, doc="CPUs ffmpeg runs on; empty: the bridge's"
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = camera_problems(self.cameras, self.paths)
        if self.host and not host_name(self.host):
            problems.append(f'host: {self.host!r} is not an IPv4 address or a host name')
        if self.host and not self.cameras:
            problems.append('cameras: none listed, but host is set')
        if ':' in self.user:
            problems.append('user: a user name cannot hold a colon')
        if bool(self.user) != bool(self.password_file):
            problems.append('user and password_file: set both or neither')
        return problems


def camera_problems(cameras, paths) -> list[str]:
    """Return why the cameras and their MediaMTX paths are not valid."""
    problems = [
        f'cameras: {camera!r} is not a camera id (letters, digits, _, -)'
        for camera in cameras
        if not CAMERA_ID.fullmatch(camera)
    ]
    twice = sorted({camera for camera in cameras if list(cameras).count(camera) > 1})
    if twice:
        problems.append(f'cameras: listed twice: {twice}')
    problems += [
        f'paths: {path!r} is not a MediaMTX path' for path in paths if not media_path(path)
    ]
    if len(paths) != len(cameras):
        problems.append(f'paths: {len(paths)} for {len(cameras)} cameras, one per camera')
    return problems


def media_path(path: str) -> bool:
    """Return True for a MediaMTX path the app takes: no '.' or '..' segment."""
    return bool(MEDIA_PATH.fullmatch(path)) and not {'.', '..'} & set(path.split('/'))


def host_name(host: str) -> bool:
    """Return True for an IPv4 address or a host name alone (no scheme, port or path)."""
    labels = host.split('.')
    if len(host) > 253 or not all(HOST_LABEL.fullmatch(label) for label in labels):
        return False
    if host.replace('.', '').isdigit():  # digits only: an IPv4 address, nothing else
        return len(labels) == 4 and all(len(label) <= 3 and int(label) <= 255 for label in labels)
    return True


@dataclass(frozen=True)
class LidarConfig:
    """The lidar scan the app draws: few points, sent while the session wants it."""

    topic: str = param(
        'perception/cloud_preview',
        live=False,
        doc='PointCloud2 topic (default: the LiDAR thinned by lidar_sector_node); empty: no scans',
    )
    hz: float = param(5.0, min=0.5, max=20.0, unit='Hz', live=False, doc='scans sent at most')
    max_points: int = param(
        1500, min=10, max=20000, live=False, doc='points of a scan at most, spread evenly'
    )
    range_m: float = param(
        30.0, min=1.0, max=300.0, unit='m', live=False, doc='farther from the lidar: left out'
    )
    self_margin: float = param(
        0.05, min=0.0, max=1.0, unit='m', live=False,
        doc='inside robot.footprint grown by this: the robot itself, left out',
    )  # fmt: skip


@dataclass(frozen=True)
class DockingConfig:
    """The docking commands: docking_node's status and the pose mark_dock stores."""

    status_timeout_sec: float = param(
        3.0,
        min=0.5,
        max=60.0,
        unit='s',
        live=False,
        doc='state.docking is left out when docking/status is older',
    )
    pose_max_age_sec: float = param(
        1.0, min=0.05, max=10.0, unit='s', live=False, doc='mark_dock refuses an older map pose'
    )


@dataclass(frozen=True)
class BridgeConfig:
    """Everything bridge_node declares (besides the shared robot.* profile)."""

    link: LinkConfig = nested(LinkConfig)
    drive: DriveConfig = nested(DriveConfig)
    telemetry: TelemetryConfig = nested(TelemetryConfig)
    commands: CommandConfig = nested(CommandConfig)
    video: VideoConfig = nested(VideoConfig)
    lidar: LidarConfig = nested(LidarConfig)
    docking: DockingConfig = nested(DockingConfig)
