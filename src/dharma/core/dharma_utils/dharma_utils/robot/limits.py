"""Motion limits: the braking model every safety check shares, and the creep of a turn in place."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


def fixed(default, **spec):
    """Declare a profile field: read at start, read-only afterwards (one model in every node)."""
    return param(default, live=False, **spec)


@dataclass(frozen=True)
class Limits:
    """Motion limits and the braking model shared by every safety check."""

    max_vx: float = fixed(0.8, min=0.0, max=10.0, unit='m/s', doc='forward / backward speed')
    max_vy: float = fixed(0.4, min=0.0, max=10.0, unit='m/s', doc='sideways speed (omni only)')
    max_wz: float = fixed(1.0, min=0.0, max=10.0, unit='rad/s', doc='yaw rate')
    max_accel: float = fixed(0.5, min=0.01, max=20.0, unit='m/s^2', doc='linear acceleration')
    max_decel: float = fixed(0.6, min=0.05, max=20.0, unit='m/s^2', doc='braking deceleration')
    max_yaw_accel: float = fixed(1.5, min=0.05, max=50.0, unit='rad/s^2', doc='yaw braking')
    reaction_time: float = fixed(
        0.25, min=0.0, max=2.0, unit='s', doc='command to braking delay (sensing + transport)'
    )
    turn_drift: float = fixed(
        0.0, min=0.0, max=0.5, unit='m', doc='how far the body wanders turning in place (legs)'
    )
    turn_front_clearance: float = fixed(
        0.0, min=0.0, max=0.5, unit='m', doc='gap kept ahead of the front edge by every turn'
    )
    turn_forward_left: float = fixed(
        0.0, min=0.0, max=0.5, unit='m/s', doc='forward creep while turning left in place'
    )
    turn_forward_right: float = fixed(
        0.0, min=0.0, max=0.5, unit='m/s', doc='forward creep while turning right in place'
    )
    turn_lateral_left: float = fixed(
        0.0, min=-0.3, max=0.3, unit='m/s', doc='sideways creep (+: left) turning left in place'
    )
    turn_lateral_right: float = fixed(
        0.0, min=-0.3, max=0.3, unit='m/s', doc='sideways creep (+: left) turning right in place'
    )
    turn_settle_time: float = fixed(
        0.0, min=0.0, max=3.0, unit='s', doc='the forward creep goes on this long after a turn'
    )
    turn_creep_fast_rate: float = fixed(
        0.0, min=0.0, max=10.0, unit='rad/s', doc='yaw rate of the least forward creep (0: off)'
    )
    turn_creep_fast_scale: float = fixed(
        1.0, min=0.0, max=1.0, doc='share of turn_forward_* left at turn_creep_fast_rate and up'
    )

    def turn_creep(self, direction: float) -> tuple[float, float]:
        """Return the (forward, left) creep (m/s) of a turn in place toward sign(direction)."""
        if direction >= 0.0:
            return self.turn_forward_left, self.turn_lateral_left
        return self.turn_forward_right, self.turn_lateral_right
