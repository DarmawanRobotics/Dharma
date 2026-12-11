"""Position hold while turning in place: odometry feedback plus the creep model."""

# A legged body walks on while it turns in place (the Lynx S10: 0.09-0.10 m/s forward at
# 0.3 rad/s, 0.05-0.07 at 1.0, right turns drifting 0.03-0.06 m/s left), so a pivot walks a
# circle. With field.pivot_hold.enabled the gate keeps the body where a turn in place began. The
# anchor is the base position in the odom frame of the first pose stamped at or after the turn's
# first command (a pose comes 0.1-0.3 s late: an older one shows the body before the turn). Each
# command of the turn then translates at gain * (anchor - base), rotated into the base frame at
# the heading the body has now (the pose's yaw plus the turn over the pose's age), less
# feedforward times the creep of the robot model at that rate (robot.limits.turn_forward_*,
# turn_lateral_*, turn_creep_fast_*; grown in with the yaw rate at max_yaw_accel), all capped at
# max_speed; the yaw rate goes as sent. The feedforward starts with the turn, the feedback once
# the anchor is known. No correction at all while the pose is missing, older than max_age_sec or
# stamped that far in the future; beyond max_offset from the anchor the hold gives up until the
# turn ends (odometry off, or a coast). A turn in place ends with any other command (a
# translation, a zero, a turn within the deadband), a mode change and every zero of the mux
# itself (watchdog, e-stop, mode switch): the next one anchors anew. The gate checks the result
# with the field like any other command and keeps the plain turn where the field turns it slower.

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from dharma_control.core.command import Command
from dharma_control.core.pivot import is_pivot
from dharma_utils.config import param
from dharma_utils.robot import Limits
from dharma_utils.safety.turn import creep_scale


@dataclass(frozen=True)
class HoldConfig:
    """Position hold while turning in place (field.pivot_hold.*; changeable while running)."""

    enabled: bool = param(
        False,
        live=True,
        doc='a turn in place (REMOTE and AUTO) translates back to where it began, from the odom'
        ' -> base TF (false: as sent)',
    )
    gain: float = param(
        1.0,
        min=0.0,
        max=5.0,
        unit='1/s',
        live=True,
        doc='correction speed per metre the body moved from where the turn began (stable while'
        ' gain times the loop delay, pose age plus the robot response, stays below 0.6)',
    )
    max_speed: float = param(
        0.15,
        min=0.0,
        max=0.5,
        unit='m/s',
        live=True,
        doc='fastest translation of the correction, the feedforward included (above the creep)',
    )
    feedforward: float = param(
        0.5,
        min=0.0,
        max=1.0,
        live=True,
        doc='share of the robot model creep (turn_forward_*, turn_lateral_*) commanded against'
        ' it from the start of the turn (0: feedback only)',
    )
    max_age_sec: float = param(
        0.3,
        min=0.02,
        max=2.0,
        unit='s',
        live=True,
        doc='an older odom pose (or one stamped this far ahead): no correction, a plain turn',
    )
    max_offset: float = param(
        0.3,
        min=0.01,
        max=2.0,
        unit='m',
        live=True,
        doc='the body further from where the turn began: no hold until the turn ends (warned)',
    )


@dataclass(frozen=True)
class OdomPose:
    """The base pose in the odom frame (m, rad) and its stamp (s, the node clock)."""

    x: float
    y: float
    yaw: float
    stamp: float

    def is_finite(self) -> bool:
        """Return True when every field is a finite number."""
        return all(math.isfinite(v) for v in (self.x, self.y, self.yaw, self.stamp))


class HoldState(Enum):
    """What the hold did with the last command."""

    OFF = 'off'  # field.pivot_hold.enabled false
    IDLE = 'idle'  # no turn in place
    WAIT = 'wait'  # turning, the newest pose is older than the turn: the feedforward alone
    STALE = 'stale'  # turning without a fresh pose: as sent
    HOLD = 'hold'  # feedback and feedforward
    GAVE_UP = 'gave_up'  # beyond max_offset: as sent until the turn ends


class PivotHold:
    """Translate a turn in place back to where it began (the gate's field.pivot_hold.*)."""

    def __init__(self, limits: Limits):
        self.limits = limits
        self.state = HoldState.OFF
        self.offset = 0.0  # m from the anchor at the newest fresh pose
        self.reset()

    def reset(self):
        """End the turn in place: the next one anchors anew."""
        self._start: float | None = None  # node clock (s) of the turn's first command
        self._remote: bool | None = None
        self._anchor: tuple[float, float] | None = None  # odom (m)
        self._gave_up = False

    def apply(
        self, cmd: Command, config: HoldConfig, remote: bool, pose: OdomPose | None, now: float
    ) -> Command:
        """Return cmd, a turn in place with the translation that holds the body in place."""
        if not config.enabled or not is_pivot(cmd) or remote != self._remote:
            self.reset()
        if not config.enabled or not is_pivot(cmd):
            self.state = HoldState.IDLE if config.enabled else HoldState.OFF
            return cmd
        if self._start is None:
            self._start, self._remote = now, remote
        if self._gave_up:
            self.state = HoldState.GAVE_UP
            return cmd
        age = now - pose.stamp if pose is not None and pose.is_finite() else math.inf
        if not abs(age) <= config.max_age_sec:  # a NaN now counts as stale too
            self.state = HoldState.STALE
            return cmd
        if self._anchor is None and pose.stamp < self._start:
            self.state = HoldState.WAIT  # the body before the turn: no anchor yet
            return self._command(cmd, config, 0.0, 0.0, now)
        if self._anchor is None:
            self._anchor = (pose.x, pose.y)
        dx, dy = self._anchor[0] - pose.x, self._anchor[1] - pose.y
        self.offset = math.hypot(dx, dy)
        if self.offset > config.max_offset:
            self._gave_up, self.state = True, HoldState.GAVE_UP
            return cmd
        heading = pose.yaw + cmd.wz * max(age, 0.0)  # the body turned on since the pose
        c, s = math.cos(heading), math.sin(heading)
        back_x, back_y = c * dx + s * dy, -s * dx + c * dy  # toward the anchor, base frame
        self.state = HoldState.HOLD
        return self._command(cmd, config, config.gain * back_x, config.gain * back_y, now)

    def creep(self, wz: float, elapsed: float) -> tuple[float, float]:
        """Return the model's (forward, left) creep (m/s) of a turn at wz, elapsed s into it."""
        lim = self.limits
        forward, left = lim.turn_creep(wz)
        grown = min(1.0, max(elapsed, 0.0) * lim.max_yaw_accel / max(abs(wz), 1e-9))
        return forward * creep_scale(lim, wz) * grown, left * grown

    def _command(self, cmd: Command, config: HoldConfig, vx: float, vy: float, now: float):
        """Return the turn with (vx, vy) less the feedforward, capped at max_speed."""
        forward, left = self.creep(cmd.wz, now - self._start)
        vx -= config.feedforward * forward
        vy -= config.feedforward * left
        speed = math.hypot(vx, vy)
        if speed > config.max_speed:
            scale = config.max_speed / speed
            vx, vy = vx * scale, vy * scale
        return Command(vx, vy, cmd.wz)
