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
