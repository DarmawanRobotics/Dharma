"""Configuration of the control mux: arbitration and protective field (read-only but one)."""

from __future__ import annotations

from dataclasses import dataclass
import re

from dharma_control.core.hold import HoldConfig
from dharma_utils.config import nested, param

MODES = ('auto', 'remote')
ARC_EXTENSIONS = ('arc', 'straight')  # where the gap beyond a curved command's stop runs
RESERVED_SOURCES = ('navigation', 'docking')  # the AUTO sources of the arbiter
SOURCE_RE = re.compile(r'^[a-zA-Z][a-zA-Z0-9_]*$')


@dataclass(frozen=True)
class MuxConfig:
    """Who may drive, how long a source may stay silent, e-stop hold and re-arm."""

    mode: str = param('auto', choices=MODES, live=False, doc='mode at start')
    remote_sources: tuple[str, ...] = param(
        ('handheld', 'dashboard'),
        live=False,
        doc='operator sources, each on control/remote/<source>/cmd_vel; the first is the default',
    )
    nav_timeout_sec: float = param(
        0.5, min=0.02, max=5.0, unit='s', live=False, doc='zero once when navigation is silent'
    )
    remote_timeout_sec: float = param(
        0.3, min=0.02, max=5.0, unit='s', live=False, doc='zero once when the operator is silent'
    )
    estop_hold_hz: float = param(
        10.0, min=1.0, max=100.0, unit='Hz', live=False, doc='zero commands while engaged'
    )
    rearm_neutral_count: int = param(
        3,
        min=1,
        max=100,
        live=False,
        doc='consecutive neutral commands the source must send before it drives again',
    )
    neutral_eps: float = param(
        0.01, min=1e-4, max=0.2, unit='m/s, rad/s', live=False, doc='neutral: every axis below'
    )
    use_hw_estop: bool = param(
        False,
        live=False,
        doc='the robot publishes control/hw_estop: its silence engages the e-stop from start',
    )
    hw_estop_timeout_sec: float = param(
        0.5,
        min=0.05,
        max=10.0,
        unit='s',
        live=False,
        doc='engage when control/hw_estop is silent this long (always, once it was heard)',
    )
    use_health_limit: bool = param(
        False, live=False, doc='scale every command by health/status speed_scale'
    )
    health_in_remote: bool = param(
        False,
        live=False,
        doc='the health speed scale limits REMOTE too (false: AUTO only, the operator drives)',
    )
    health_timeout_sec: float = param(
        3.0, min=0.1, max=60.0, unit='s', live=False, doc='older health/status is stale'
    )
    health_stale_scale: float = param(
        0.0,
        min=0.0,
        max=1.0,
        live=False,
        doc='speed scale while health/status is missing or stale (0: stop)',
    )
    status_hz: float = param(
        2.0, min=0.2, max=50.0, unit='Hz', live=False, doc='control/status period (also on change)'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = [
            f'remote_sources: {name!r} is not a valid topic name token'
            for name in self.remote_sources
            if not SOURCE_RE.match(name)
        ]
        problems += [
            f'remote_sources: {name!r} is reserved for an AUTO source'
            for name in self.remote_sources
            if name in RESERVED_SOURCES
        ]
        if len(set(self.remote_sources)) != len(self.remote_sources):
            problems.append('remote_sources: duplicate names')
        if self.mode == 'remote' and not self.remote_sources:
            problems.append('mode remote needs at least one remote source')
        return problems


@dataclass(frozen=True)
class FieldConfig:
    """Protective field: margins, minimum speeds, scan freshness and degraded REMOTE driving."""

    in_remote: bool = param(
        True,
        doc='REMOTE obstacle avoidance: the field in REMOTE too (false: capped only; changeable)',
    )
    margin: float = param(
        0.15,
        min=0.0,
        max=2.0,
        unit='m',
        live=True,
        doc='gap kept to an obstacle in AUTO (changeable)',
    )
    remote_margin: float = param(
        0.10,
        min=0.0,
        max=2.0,
        unit='m',
        live=True,
        doc='gap kept to an obstacle in REMOTE (changeable)',
    )
    lateral_margin: float = param(
        0.10,
        min=0.0,
        max=1.0,
        unit='m',
        live=True,
        doc='extra width of the swept path (changeable)',
    )
    human_speed: float = param(
        0.5,
        min=0.0,
        max=3.0,
        unit='m/s',
        live=False,
        doc='assumed speed of a person walking toward the robot (ISO/TS 15066 separation)',
    )
    yaw_margin: float = param(
        0.10,
        min=0.0,
        max=1.0,
        unit='rad',
        live=True,
        doc='turn kept short of a contact (changeable)',
    )
    arc_extension: str = param(
        'arc',
        choices=ARC_EXTENSIONS,
        live=False,
        doc='the gap beyond where a curved command stops runs along its arc or straight on',
    )
    remote_creep_speed: float = param(
        0.0,
        min=0.0,
        max=0.5,
        unit='m/s',
        live=False,
        doc='REMOTE below this speed: the person allowance shrinks with the speed (0: off)',
    )
    steer_straight: bool = param(
        False,
        live=False,
        doc='a steering command (moving more than turning) is not held by the turn-in-place room;'
        ' when its turn does not fit but the lane straight on is clear it drives straight',
    )
    release_ramp: bool = param(
        False,
        live=False,
        doc='after a cut the output grows from the robot speed at max_accel (false: at once)',
    )
    min_speed: float = param(
        0.02, min=0.0, max=0.5, unit='m/s', live=False, doc='a slower allowed speed stops instead'
    )
    min_yaw_rate: float = param(
        0.05, min=0.0, max=1.0, unit='rad/s', live=False, doc='a slower allowed turn stops instead'
    )
    remote_degraded_speed: float = param(
        0.15,
        min=0.0,
        max=10.0,
        unit='m/s',
        live=False,
        doc='REMOTE with a stale or blind scan: fastest point of the body (above it: no cap)',
    )
    remote_unseen_hold: bool = param(
        False,
        live=False,
        doc='REMOTE never moves toward unseen sectors (false: at remote_degraded_speed)',
    )
    scan_timeout_sec: float = param(
        0.5, min=0.05, max=5.0, unit='s', live=False, doc='scan receive age (monotonic) limit'
    )
    scan_max_age_sec: float = param(
        0.5, min=0.05, max=5.0, unit='s', live=False, doc='scan header stamp age limit'
    )
    scan_clock_tolerance_sec: float = param(
        0.1, min=0.0, max=1.0, unit='s', live=False, doc='accepted negative stamp age (clocks)'
    )
    min_gap: float = param(
        0.0,
        min=0.0,
        max=1.0,
        unit='m',
        live=False,
        doc='floor of margin, the REMOTE stop gap and lateral_margin: smaller sizes, from the'
        ' app too, are raised and warned (0: off)',
    )
    min_yaw_gap: float = param(
        0.0,
        min=0.0,
        max=1.0,
        unit='rad',
        live=False,
        doc='floor of yaw_margin: a smaller one, from the app too, is raised and warned (0: off)',
    )
    unseen_in_remote: bool = param(
        True,
        live=False,
        doc='with known_free.enabled and in_remote, REMOTE keeps the known-free rule too',
    )
    pivot_min_rate: float = param(
        0.0,
        min=0.0,
        max=10.0,
        unit='rad/s',
        live=False,
        doc='REMOTE: a turn in place goes at least this fast (at most max_wz), checked by the'
        ' field as that turn (0: off)',
    )
    # REMOTE and AUTO: a turn in place translates back to where it began (core/hold.py)
    pivot_hold: HoldConfig = nested(HoldConfig)
    static_enabled: bool = param(
        False,
        live=False,
        doc='perception/safety_moving splits the obstacles: a static one gets the static_* sizes'
        ' and no person allowance (false, or no fresh safety_moving: every obstacle is moving)',
    )
    static_margin: float = param(
        -1.0,
        min=-1.0,
        max=2.0,
        unit='m',
        live=True,
        doc='gap kept to a static obstacle ahead, no person allowance; at most the gap of the'
        ' mode (margin, remote_margin) (negative: that gap; changeable)',
    )
    static_lateral_margin: float = param(
        -1.0,
        min=-1.0,
        max=1.0,
        unit='m',
        live=True,
        doc='extra width of the swept path at a static obstacle; at most lateral_margin'
        ' (negative: lateral_margin; changeable)',
    )
    static_min_gap: float = param(
        -1.0,
        min=-1.0,
        max=1.0,
        unit='m',
        live=False,
        doc='floor of static_margin and static_lateral_margin: smaller sizes are raised and'
        ' warned (negative: min_gap)',
    )
    static_slow_distance: float = param(
        0.5,
        min=0.0,
        max=5.0,
        unit='m',
        live=False,
        doc='a static obstacle this close to the body caps the speed at static_slow_speed: a'
        ' person standing still may move (0: no cap)',
    )
    static_slow_speed: float = param(
        0.3,
        min=0.0,
        max=3.0,
        unit='m/s',
        live=False,
        doc='fastest translation while a static obstacle is within static_slow_distance',
    )
