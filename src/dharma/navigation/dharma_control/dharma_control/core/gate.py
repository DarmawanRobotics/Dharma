"""The last checks before the robot: speed envelope, health speed scale, protective field."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

from dharma_control.core.command import ZERO, Command, speed_ratio
from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_control.core.envelope import Envelope, HealthLimit
from dharma_control.core.field import FieldResult, FieldState, ProtectiveField
from dharma_control.core.pivot import pivot_rate
from dharma_control.core.ramp import ReleaseRamp
from dharma_control.core.scan import ScanData, ScanMonitor, ScanView
from dharma_utils.robot import RobotProfile
from dharma_utils.safety import TURN_MARGIN_M, KnownFreeConfig, UnseenFeed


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
    """Envelope (clamp first), REMOTE pivot rate, health scale, protective field, release ramp."""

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
        self.last = None  # (the command the field saw, REMOTE, monotonic time): the field view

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

    def apply(self, cmd: Command, remote: bool, received_now: float, now: float) -> GateResult:
        """Return the command that may reach the robot (monotonic and node-clock times)."""
        env = self.envelope.apply(cmd)
        if not env.finite:
            self.ramp.stopped(received_now)  # the robot gets a zero for the dropped command
            return GateResult(ZERO, FieldState.STOP, 0.0, 0.0, finite=False)
        wanted = self.pivot(env.command) if remote else env.command
        health = self.health_scale(remote, received_now)
        limited = wanted.scaled(health) if health < 1.0 else wanted
        view = self.view(received_now, now)
        self.last = (limited, remote, received_now)
        result: FieldResult = self.field.limit(limited, view, remote)
        out, state = self.ramp.limit(result.command, received_now), result.state
        if out != result.command:
            # slower is not always clear: with field.arc_extension straight the gap beyond the
            # stop runs along the heading reached there, and a slower curve stops at another one
            again = self.field.limit(out, view, remote)
            if again.command != out:  # the field holds the robot: report it
                out, state = again.command, again.state
        self.ramp.sent(limited, out, received_now)
        scale = speed_ratio(cmd, out)
        return GateResult(out, state, result.clearance, scale, True, env.clipped)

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
