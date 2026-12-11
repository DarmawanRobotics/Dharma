"""The last checks before the robot: speed envelope, health speed scale, protective field."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

from dharma_control.core.command import ZERO, Command, speed_ratio
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.envelope import Envelope, HealthLimit
from dharma_control.core.field import FieldResult, FieldState, ProtectiveField
from dharma_control.core.hold import OdomPose, PivotHold
from dharma_control.core.pivot import pivot_rate
from dharma_control.core.ramp import ReleaseRamp
from dharma_control.core.scan import ScanData, ScanMonitor, ScanView
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import TURN_MARGIN_M, KnownFreeConfig, UnseenFeed

EPS = 1e-9


@dataclass(frozen=True)
class GateResult:
    """The command for the robot and what limited it."""

    command: Command
    field: FieldState
    clearance: float = math.inf
    speed_scale: float = 1.0
    finite: bool = True
    clipped: bool = False


class Gate:
    """Envelope, REMOTE pivot rate, pivot hold, health scale, protective field, release ramp."""

    def __init__(
        self,
        robot: RobotProfile,
        mux: MuxConfig,
        field: FieldConfig,
        turn_margin=TURN_MARGIN_M,
        known_free: KnownFreeConfig | None = None,
    ):
        known_free = known_free or KnownFreeConfig()
        self.envelope = Envelope(robot)
        self.health = HealthLimit(
            mux.use_health_limit, mux.health_timeout_sec, mux.health_stale_scale
        )
        self.health_in_remote = mux.health_in_remote  # false: REMOTE is never health-scaled
        self.scan = ScanMonitor(robot.frames.base, field)
        self.field = ProtectiveField(robot, field, turn_margin, known_free)
        self.unseen = UnseenFeed(robot.footprint, robot.frames.base, known_free)
        self.ramp = ReleaseRamp(robot.limits, field.release_ramp)
        self.hold = PivotHold(robot.limits)  # field.pivot_hold.*, read from the field's config
        self.last = None  # (the command the field saw, REMOTE, monotonic time): the field view

    @property
    def holding(self) -> bool:
        """Return True while field.pivot_hold.enabled: the node supplies the odom pose."""
        return self.field.config.pivot_hold.enabled

    def stopped(self, received_now: float):
        """Note a zero the mux published itself: a cut for the ramp, the end of a turn."""
        self.ramp.stopped(received_now)
        self.hold.reset()

    def health_scale(self, remote: bool, received_now: float) -> float:
        """Return health's speed scale for the mode: 1 in REMOTE unless health_in_remote."""
        if remote and not self.health_in_remote:
            return 1.0
        return self.health.scale(received_now)

    def update_scan(self, scan: ScanData, received: float) -> str:
        """Store a safety scan (monotonic receive time); return its problem or ''."""
        return self.scan.update(scan, received)

    def update_moving(self, scan: ScanData, received: float) -> str:
        """Store a perception/safety_moving (monotonic receive time); return its problem or ''."""
        return self.scan.update_moving(scan, received)

    def view(self, received_now: float, now: float) -> ScanView:
        """Return the current scan view (monotonic and node-clock times), unseen space too."""
        view = self.scan.view(received_now, now)
        space = self.unseen.space(self.scan.stamp)
        return view if space is None else replace(view, unseen=space)

    def apply(
        self,
        cmd: Command,
        remote: bool,
        received_now: float,
        now: float,
        pose: OdomPose | None = None,
    ) -> GateResult:
        """Return the command that may reach the robot (monotonic and node-clock times)."""
        # pose: base in the odom frame for field.pivot_hold (None: none, or the hold is off)
        env = self.envelope.apply(cmd)
        if not env.finite:
            self.stopped(received_now)  # the robot gets a zero for the dropped command
            return GateResult(ZERO, FieldState.STOP, 0.0, 0.0, finite=False)
        wanted = self.pivot(env.command) if remote else env.command
        held = self.held(wanted, remote, pose, now)
        health = self.health_scale(remote, received_now)
        plain = wanted.scaled(health) if health < 1.0 else wanted
        limited = plain if held is wanted else held.scaled(health)  # the correction scaled too
        view = self.view(received_now, now)
        result, limited = self.checked(limited, plain, view, remote)
        self.last = (limited, remote, received_now)
        out, state = self.ramp.limit(result.command, received_now), result.state
        if out != result.command:
            # slower is not always clear: with field.arc_extension straight the gap beyond the
            # stop runs along the heading reached there, and a slower curve stops at another one
            again = self.field.limit(out, view, remote)
            if again.command != out:  # the field holds the robot: report it
                out, state = again.command, again.state
        self.ramp.sent(limited, out, received_now)
        asked = cmd if limited is plain else Command(0.0, 0.0, cmd.wz)  # held: its turn counts
        scale = speed_ratio(asked, out)
        return GateResult(out, state, result.clearance, scale, True, env.clipped)

    def held(self, wanted: Command, remote: bool, pose: OdomPose | None, now: float) -> Command:
        """Return wanted, a turn in place with the translation of field.pivot_hold."""
        held = self.hold.apply(wanted, self.field.config.pivot_hold, remote, pose, now)
        if held == wanted or self.ramp.active:  # the release ramp grows the plain turn back
            return wanted
        return self.envelope.apply(held).command  # diff kinematics: no sideways correction

    def checked(self, held: Command, plain: Command, view: ScanView, remote: bool) -> tuple:
        """Return (field result, command checked): the held turn, or the plain one if faster."""
        result = self.field.limit(held, view, remote)
        if held is plain or result.command == held:
            return result, held
        alone = self.field.limit(plain, view, remote)  # the hold never slows a turn it allows
        out = result.command
        if out.speed > EPS and abs(out.wz) >= abs(alone.command.wz) - EPS:
            return result, held  # part of the correction passes, the turn no slower
        return alone, plain

    def pivot(self, cmd: Command) -> Command:
        """Return a REMOTE command, a slow turn in place raised to field.pivot_min_rate."""
        # before the health scale and the field, so they limit the turn the robot makes; apply()'s
        # second field check of a ramped output raises nothing (the ramp grows the raised turn)
        return pivot_rate(cmd, self.field.config.pivot_min_rate, self.envelope.max_wz)

    def idle_state(self, remote: bool, received_now: float, now: float) -> FieldResult:
        """Return the field state for a robot standing still (status while nothing drives)."""
        result = self.field.limit(ZERO, self.view(received_now, now), remote)
        health = self.health_scale(remote, received_now)
        return replace(result, scale=result.scale * health) if health < 1.0 else result
