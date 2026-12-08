"""Configuration of bridge_node: link, driving, telemetry and commands."""

from __future__ import annotations

from dataclasses import dataclass
import re

from dharma_utils.config import nested, param
from dharma_utils.io import SITES_DIR  # the stack's default, where dharma_mapping saves sites

SERVICE_TOKEN = re.compile(r'[A-Za-z][A-Za-z0-9_]*')  # one name below the driver namespace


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


@dataclass(frozen=True)
class CommandConfig:
    """Named commands: where routes live, the follower and call timeouts."""

    sites_dir: str = param(SITES_DIR, live=False, doc='one directory per site (routes)')
    follower_node: str = param(
        'path_follower_node', live=False, doc='node whose speed.cruise nav_speed sets'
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
class BridgeConfig:
    """Everything bridge_node declares (besides the shared robot.* profile)."""

    link: LinkConfig = nested(LinkConfig)
    drive: DriveConfig = nested(DriveConfig)
    telemetry: TelemetryConfig = nested(TelemetryConfig)
    commands: CommandConfig = nested(CommandConfig)
