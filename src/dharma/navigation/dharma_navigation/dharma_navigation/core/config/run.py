"""Follower run options: hooks at stop points, inspection and the speed regulator."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class HookConfig:
    """std_srvs/Trigger services called by the follower (read-only)."""

    start: tuple[str, ...] = param(
        (), live=False, doc='called on start; the robot waits for every success'
    )
    stop: tuple[str, ...] = param((), live=False, doc='called on stop (not waited for)')
    inspection: tuple[str, ...] = param((), live=False, doc='called at every stop point')
    timeout_sec: float = param(
        5.0, min=0.1, max=120.0, unit='s', live=False, doc='start and stop hook timeout'
    )
    inspection_timeout_sec: float = param(
        20.0, min=0.1, max=600.0, unit='s', doc='a stop waits this long for inspections'
    )


@dataclass(frozen=True)
class InspectionConfig:
    """Backing up after the inspection at a stop point, before the route goes on."""

    reverse_distance_m: float = param(
        0.0, min=0.0, max=5.0, unit='m', doc='back up this far after the dwell (0: off)'
    )
    reverse_speed: float = param(
        0.1, min=0.01, max=1.0, unit='m/s', doc='backing-up speed (360 deg guard, rear sectors)'
    )


@dataclass(frozen=True)
class RegulatorConfig:
    """Slowing down on sharp turns (steering controllers)."""

    enabled: bool = param(False, doc='scale the speed down when turning hard')
    reference_yaw_rate: float = param(
        0.3, min=0.0, max=5.0, unit='rad/s', doc='turning slower than this needs no slow-down'
    )
    kp: float = param(0.5, min=0.0, max=10.0, unit='s/rad', doc='scale per rad/s above it')
    ki: float = param(0.0, min=0.0, max=10.0, unit='1/rad', doc='scale per integrated rad')
    integral_limit: float = param(1.0, min=0.0, max=10.0, unit='rad', doc='anti-windup clamp')
    min_scale: float = param(0.3, min=0.0, max=1.0, doc='never slower than this fraction')


@dataclass(frozen=True)
class TurnConfig:
    """Turns in place fast enough to stay in place (a body that walks on while it turns)."""

    pivot_min_rate: float = param(
        0.0,
        min=0.0,
        max=5.0,
        unit='rad/s',
        doc='a turn in place goes at least this fast (at most robot max_wz) until it brakes'
        ' onto the heading (0: off, as the phases ask)',
    )
    coast: float = param(
        0.12,
        min=0.0,
        max=0.5,
        unit='rad',
        doc='the robot turns on this far after the turn is cut: the raised turn has braked'
        ' to 0 this far before the heading',
    )


@dataclass(frozen=True)
class JoinConfig:
    """Walking onto the route when navigation starts beside it."""

    max_distance: float = param(
        3.0, min=0.0, max=50.0, unit='m', doc='a robot this far walks onto the route (0: off)'
    )
    timeout_sec: float = param(
        60.0, min=1.0, max=600.0, unit='s', doc='give up and follow from where it is'
    )
    on_route: float = param(0.15, min=0.01, max=2.0, unit='m', doc='joined within this')
