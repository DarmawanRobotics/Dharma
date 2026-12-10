"""Configuration of path_follower_node (robot geometry and limits come from robot.*)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_navigation.core.avoidance_modes import AVOIDANCE_MODES
from dharma_navigation.core.config.loader import ProcessingConfig
from dharma_navigation.core.config.run import HookConfig, InspectionConfig, RegulatorConfig
from dharma_navigation.core.config.shift import (
    BacktrackConfig,
    DetourConfig,
    MakeRoomConfig,
    PathShiftConfig,
    RetreatConfig,
)
from dharma_navigation.core.controllers import CONTROLLERS
from dharma_utils.config import nested, param
from dharma_utils.safety import BlindConfig, KnownFreeConfig


@dataclass(frozen=True)
class SpeedConfig:
    """Speed profile along the route; accel and decel are capped by robot.limits."""

    cruise: float = param(0.4, min=0.01, max=5.0, unit='m/s', doc='cruise speed')
    min_speed: float = param(0.1, min=0.0, max=5.0, unit='m/s', doc='floor of the curve limit')
    approach_speed: float = param(
        0.15, min=0.01, max=5.0, unit='m/s', doc='speed at stop points and the route end'
    )
    lateral_accel: float = param(
        0.3, min=0.01, max=10.0, unit='m/s^2', doc='curve limit v = sqrt(a / curvature)'
    )
    accel: float = param(0.3, min=0.01, max=20.0, unit='m/s^2', doc='comfortable acceleration')
    decel: float = param(0.3, min=0.01, max=20.0, unit='m/s^2', doc='comfortable braking')
    smoothing: float = param(
        0.5, min=0.05, max=1.0, doc='weight of a new yaw rate / sideways command (1: off)'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if self.min_speed > self.cruise:
            problems.append('min_speed must not exceed cruise')
        if self.approach_speed > self.cruise:
            problems.append('approach_speed must not exceed cruise')
        return problems


@dataclass(frozen=True)
class SafetyConfig:
    """Timeouts and margins of the supervisor (read-only at runtime)."""

    stop_margin: float = param(
        0.3, min=0.0, max=5.0, unit='m', live=False, doc='gap kept to obstacles when stopping'
    )
    yaw_margin_deg: float = param(
        5.0, min=0.0, max=90.0, unit='deg', live=False, doc='turning room kept to obstacles'
    )
    scan_timeout_sec: float = param(
        0.5, min=0.05, max=5.0, unit='s', live=False, doc='older safety scans stop the robot'
    )
    avoidance_timeout_sec: float = param(
        0.5, min=0.05, max=5.0, unit='s', live=False, doc='older avoidance (reactive) stops it'
    )
    tf_timeout_sec: float = param(
        0.5, min=0.05, max=5.0, unit='s', live=False, doc='an older pose stops the robot'
    )
    tf_compensate_sec: float = param(
        0.1, min=0.0, max=5.0, unit='s', live=False, doc='older poses are predicted forward'
    )
    clock_tolerance_sec: float = param(
        0.1, min=0.0, max=5.0, unit='s', live=False, doc='a pose from further in the future: clock'
    )
    emergency_release_sec: float = param(
        1.0, min=0.0, max=30.0, unit='s', doc='an emergency stop holds this long after it clears'
    )
    lateral_margin: float = param(
        0.10,
        min=0.0,
        max=1.0,
        unit='m',
        live=False,
        doc='extra width of the guarded path, >= the control field.lateral_margin',
    )
    human_speed: float = param(
        0.5,
        min=0.0,
        max=3.0,
        unit='m/s',
        live=False,
        doc='assumed speed of a person walking toward the robot, >= the control field.human_speed',
    )
    pass_margin: float = param(
        0.15,
        min=0.0,
        max=5.0,
        unit='m',
        live=False,
        doc='gap kept to a point passed within lateral_margin, >= the control field.margin',
    )
    blocked_timeout_sec: float = param(
        10.0, min=0.5, max=600.0, unit='s', doc='standing still this long: BLOCKED'
    )
    stall_distance: float = param(
        0.1, min=0.0, max=2.0, unit='m', doc='moved less than this (measured): standing still'
    )
    stall_yaw_deg: float = param(
        10.0, min=0.0, max=180.0, unit='deg', doc='turned less than this: standing still'
    )
    off_path_slow: float = param(
        0.6, min=0.05, max=10.0, unit='m', doc='further from the route: slow to the floor speed'
    )
    off_path_stop: float = param(
        1.5, min=0.1, max=20.0, unit='m', doc='further from the route: OFF_PATH, stopped'
    )
    check_measured: bool = param(
        False, live=False, doc='also guard the measured motion (coasting, creep, drift)'
    )
    measured_deadband: float = param(
        0.05,
        min=0.0,
        max=1.0,
        unit='m/s',
        live=False,
        doc='check_measured: measured motion beyond the command by more is guarded (sway: less)',
    )
    # the static rule: obstacles perception/safety_moving shows static (missing or stale: none)
    static_enabled: bool = param(
        False, live=False, doc='obstacles known static: static_* margins, no person allowance'
    )
    static_lateral_margin: float = param(
        0.06, min=0.0, max=1.0, unit='m', live=False, doc='lateral_margin to static obstacles'
    )
    static_pass_margin: float = param(
        0.07, min=0.0, max=5.0, unit='m', live=False, doc='pass_margin to static obstacles'
    )
    static_slow_distance: float = param(
        0.5, min=0.0, max=5.0, unit='m', live=False, doc='a static obstacle this near: slow'
    )
    static_slow_speed: float = param(
        0.3, min=0.05, max=5.0, unit='m/s', live=False, doc='speed cap near a static obstacle'
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        problems = []
        if self.tf_compensate_sec > self.tf_timeout_sec:
            problems.append('tf_compensate_sec must not exceed tf_timeout_sec')
        if self.off_path_slow > self.off_path_stop:
            problems.append('off_path_slow must not exceed off_path_stop')
        if self.static_enabled and self.static_lateral_margin > self.lateral_margin:
            problems.append('static_lateral_margin must not exceed lateral_margin')
        if self.static_enabled and self.static_pass_margin > self.pass_margin:
            problems.append('static_pass_margin must not exceed pass_margin')
        return problems

    def check_control(
        self, lateral_margin: float, human_speed: float = 0.0, margin: float = 0.0
    ) -> list[str]:
        """Return why the guard would plan motions the control field refuses (its values)."""
        problems = []
        if self.pass_margin < margin - 1e-9:
            problems.append(
                f'safety.pass_margin {self.pass_margin:.2f} m is below the control field margin'
                f' {margin:.2f} m: the mux stops passes the guard plans'
            )
        if self.lateral_margin < lateral_margin - 1e-9:
            problems.append(
                f'safety.lateral_margin {self.lateral_margin:.2f} m is below the control field'
                f' lateral_margin {lateral_margin:.2f} m: the mux refuses passes the guard plans'
            )
        if self.human_speed < human_speed - 1e-9:
            problems.append(
                f'safety.human_speed {self.human_speed:.2f} m/s is below the control field'
                f' human_speed {human_speed:.2f} m/s: the mux stops what the guard allows'
            )
        return problems


@dataclass(frozen=True)
class ApproachConfig:
    """Stop points and the final x, y, yaw approach."""

    radius: float = param(
        0.5, min=0.05, max=5.0, unit='m', doc='this close (along the route) the approach starts'
    )
    skip_margin: float = param(
        0.5, min=0.05, max=10.0, unit='m', doc='progress this far past a stop: skipped'
    )
    timeout_sec: float = param(
        20.0, min=1.0, max=600.0, unit='s', doc='give up converging (paused time not counted)'
    )
    kp_xy: float = param(1.2, min=0.0, max=10.0, unit='1/s', doc='gain on the position error')
    kp_yaw: float = param(1.5, min=0.0, max=10.0, unit='1/s', doc='gain on the yaw error')
    max_speed: float = param(0.2, min=0.01, max=2.0, unit='m/s', doc='approach speed cap')
    max_yaw_rate: float = param(0.6, min=0.01, max=5.0, unit='rad/s', doc='yaw rate cap')
    min_speed: float = param(
        0.04, min=0.0, max=1.0, unit='m/s', doc='floor to beat the robot deadband'
    )
    position_tolerance: float = param(0.05, min=0.005, max=1.0, unit='m', doc='arrived within')
    yaw_tolerance_deg: float = param(3.0, min=0.1, max=45.0, unit='deg', doc='aligned within')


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


@dataclass(frozen=True)
class FollowerConfig:
    """path_follower_node parameters."""

    control_rate: float = param(20.0, min=1.0, max=200.0, unit='Hz', live=False, doc='loop rate')
    controller: str = param(
        '',
        choices=lambda: ('', *CONTROLLERS.names()),  # empty: from robot.kinematics
        doc='path controller (dharma.controllers; empty: holonomic omni, pure_pursuit diff)',
    )
    avoidance_mode: str = param(
        '',
        choices=lambda: ('', *AVOIDANCE_MODES.names()),
        doc='how to pass obstacles (dharma.avoidance_modes, path_shift omni only;'
        ' empty: path_shift omni, reactive diff)',
    )
    loop_route: bool = param(False, doc='restart a closed route at its end (patrol)')
    loop_close_distance: float = param(
        1.0, min=0.0, max=20.0, unit='m', doc='end this close to the start: a closed route'
    )
    require_localization: bool = param(True, doc='pause while localization/status is NONE')
    pose_wait_sec: float = param(
        2.0,
        min=0.0,
        max=30.0,
        unit='s',
        doc='navigation/start waits this long for the robot pose before refusing',
    )
    control_node: str = param(
        'control_mux_node',
        live=False,
        doc='control mux whose field the guard must cover (checked once; empty: no check)',
    )
    low_battery: float = param(0.2, min=0.0, max=1.0, doc='below: finish the lap, no new one')
    critical_battery: float = param(0.1, min=0.0, max=1.0, doc='below: pause (reason battery)')
    battery_hysteresis: float = param(0.05, min=0.0, max=0.5, doc='recharge above + this')
    battery_scale: float = param(
        1.0, min=1e-4, max=100.0, doc='battery percentage times this is 0..1 (0..100: 0.01)'
    )
    speed: SpeedConfig = nested(SpeedConfig)
    safety: SafetyConfig = nested(SafetyConfig)
    blind: BlindConfig = nested(BlindConfig)
    known_free: KnownFreeConfig = nested(KnownFreeConfig)
    path_shift: PathShiftConfig = nested(PathShiftConfig)
    detour: DetourConfig = nested(DetourConfig)
    backtrack: BacktrackConfig = nested(BacktrackConfig)
    make_room: MakeRoomConfig = nested(MakeRoomConfig)
    retreat: RetreatConfig = nested(RetreatConfig)
    approach: ApproachConfig = nested(ApproachConfig)
    turn: TurnConfig = nested(TurnConfig)
    join: JoinConfig = nested(JoinConfig)
    hooks: HookConfig = nested(HookConfig)
    inspection: InspectionConfig = nested(InspectionConfig)
    regulator: RegulatorConfig = nested(RegulatorConfig)
    processing: ProcessingConfig = nested(ProcessingConfig)
    markers: bool = param(True, doc='publish RViz markers')

    def validate(self) -> list[str]:
        """Return cross-field problems (nested sections validate themselves)."""
        problems = []
        if self.critical_battery > self.low_battery:
            problems.append('critical_battery must not exceed low_battery')
        return problems

    def check_control(self, lateral_margin, human_speed=0.0, margin=0.0, turn_margin=None):
        """Return why the follower would plan motions the control mux refuses (its values)."""
        problems = self.safety.check_control(lateral_margin, human_speed, margin)
        if turn_margin is not None and self.blind.turn_margin_m > turn_margin + 1e-9:
            problems.append(
                f'blind.turn_margin_m {self.blind.turn_margin_m:.2f} m is above the control mux'
                f' blind.turn_margin_m {turn_margin:.2f} m: the mux stops turns the guard plans'
            )
        return problems
