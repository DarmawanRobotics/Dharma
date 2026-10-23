"""Conditions that stop or slow the follower: stale poses and scans, stalls, off path, battery."""

from dataclasses import dataclass
from enum import Enum

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.follower.state import Inputs
from dharma_utils.math import Pose2D


class Problem(Enum):
    """Why the robot cannot move now; the name starts the status message."""

    TF_STARTING = 'no robot pose yet'
    TF_STALE = 'the robot pose is too old'
    TF_CLOCK = 'the robot pose is from the future (clock mismatch?)'
    SCAN_STALE = 'no fresh perception/safety_scan'
    SCAN_BLIND = 'the safety scan is blind (blocked sectors)'
    AVOIDANCE_STALE = 'no fresh navigation/avoidance'
    EMERGENCY = 'obstacle in the emergency cone'


@dataclass(frozen=True)
class PoseCheck:
    """The pose to use (predicted when slightly old) or the problem."""

    pose: Pose2D | None
    problem: Problem | None
    predicted: bool = False


class Supervisor:
    """Stateful checks of one navigation run."""

    def __init__(self, config: FollowerConfig):
        self.config = config
        self.had_pose = False
        self.stalled_sec = 0.0
        self.emergency_clear_sec = None
        self.battery_low = False
        self.battery_critical = False

    def reset(self):
        """Forget the stall time (new start, new route)."""
        self.stalled_sec = 0.0

    def pose(self, inputs: Inputs) -> PoseCheck:
        """Check the TF pose; between tf_compensate_sec and tf_timeout_sec predict it forward."""
        cfg = self.config.safety
        if inputs.pose is None:
            return PoseCheck(None, Problem.TF_STALE if self.had_pose else Problem.TF_STARTING)
        age = inputs.pose.age
        if age < -cfg.clock_tolerance_sec:
            return PoseCheck(None, Problem.TF_CLOCK)
        if age > cfg.tf_timeout_sec or not inputs.pose.pose.is_finite():
            return PoseCheck(None, Problem.TF_STALE if self.had_pose else Problem.TF_STARTING)
        self.had_pose = True
        pose, twist = inputs.pose.pose, inputs.twist
        if age < cfg.tf_compensate_sec or twist is None:
            return PoseCheck(pose, None)
        moved = Pose2D(twist.vx * age, twist.vy * age, twist.wz * age)
        return PoseCheck(pose @ moved, None, True)

    def scan(self, inputs: Inputs) -> Problem | None:
        """Return a problem with the safety scan, or None."""
        scan = inputs.scan
        if scan is None or not 0.0 <= scan.age <= self.config.safety.scan_timeout_sec:
            return Problem.SCAN_STALE
        return Problem.SCAN_BLIND if scan.blocked else None

    def avoidance(self, inputs: Inputs, required: bool) -> Problem | None:
        """Return an avoidance problem: emergency always, staleness when required."""
        fresh = inputs.avoidance is not None
        fresh = fresh and inputs.avoidance_age <= self.config.safety.avoidance_timeout_sec
        if fresh and inputs.avoidance.emergency:
            self.emergency_clear_sec = 0.0
        elif self.emergency_clear_sec is not None:
            self.emergency_clear_sec += inputs.dt
            if self.emergency_clear_sec >= self.config.safety.emergency_release_sec:
                self.emergency_clear_sec = None
        if self.emergency_clear_sec is not None:
            return Problem.EMERGENCY
        if required and not fresh:
            return Problem.AVOIDANCE_STALE
        return None

    def blocked(self, stalled: bool, dt: float) -> bool:
        """Count the time the robot could not move; True once it reached blocked_timeout_sec."""
        self.stalled_sec = self.stalled_sec + dt if stalled else 0.0
        return self.stalled_sec >= self.config.safety.blocked_timeout_sec

    def off_path(self, cross_track: float) -> tuple[bool, bool]:
        """Return (slow, stop) for the distance from the route beyond the path offset."""
        cfg = self.config.safety
        return cross_track > cfg.off_path_slow, cross_track > cfg.off_path_stop

    def battery(self, fraction: float) -> tuple[bool, bool]:
        """Update the battery levels from a 0..1 reading (others ignored); (low, critical)."""
        if not 0.0 <= fraction <= 1.0:
            return self.battery_low, self.battery_critical
        cfg = self.config
        up = cfg.battery_hysteresis
        self.battery_low = fraction < cfg.low_battery + (up if self.battery_low else 0.0)
        critical = cfg.critical_battery + (up if self.battery_critical else 0.0)
        self.battery_critical = fraction < critical
        return self.battery_low, self.battery_critical
