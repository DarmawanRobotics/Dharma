"""Parameters of the NeuPAN controller: neupan.* on the path follower (no NeuPAN needed)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param


@dataclass(frozen=True)
class NeuPANConfig:
    """Parameters of the NeuPAN controller (a change rebuilds it: about a second)."""

    dune_checkpoint: str = param(
        '', doc='DUNE model (.pth) for robot.footprint; empty: the packaged S10 model'
    )
    receding: int = param(10, min=2, max=50, doc='MPC steps')
    step_time: float = param(0.1, min=0.02, max=1.0, unit='s', doc='MPC step')
    solve_period: float = param(
        0.1, min=0.0, max=1.0, unit='s', doc='NeuPAN solves at most this often (0: every tick)'
    )
    iter_num: int = param(2, min=1, max=10, doc='proximal iterations per solve')
    iter_threshold: float = param(0.1, min=0.0, max=10.0, doc='stop iterating below this change')
    dune_max_num: int = param(100, min=1, max=1000, doc='obstacle points into DUNE, nearest')
    nrmp_max_num: int = param(10, min=1, max=100, doc='obstacle points per step in the MPC')
    q_s: float = param(1.0, min=0.0, max=100.0, doc='weight of the route (state cost)')
    p_u: float = param(1.0, min=0.0, max=100.0, doc='weight of the reference speed')
    eta: float = param(1.0, min=0.0, max=1000.0, doc='weight of the clearance slack')
    d_max: float = param(0.25, min=0.0, max=5.0, unit='m', doc='clearance it aims for')
    d_min: float = param(0.05, min=0.0, max=5.0, unit='m', doc='clearance it keeps at least')
    ro_obs: float = param(400.0, min=1.0, max=1e5, doc='penalty of a collision constraint')
    bk: float = param(0.1, min=0.0, max=10.0, doc='proximal coefficient')
    collision_threshold: float = param(
        0.05, min=0.0, max=1.0, unit='m', doc='a point this close to the body: NeuPAN holds'
    )
    range_m: float = param(5.0, min=0.5, max=30.0, unit='m', doc='obstacle points this close')
    voxel_m: float = param(0.05, min=0.0, max=1.0, unit='m', doc='one point per cell (0: all)')
    unseen: bool = param(True, doc='directions without scan data count as obstacles')
    path_window: float = param(
        6.0, min=0.5, max=50.0, unit='m', doc='route ahead given to NeuPAN as its initial path'
    )
    path_spacing: float = param(0.1, min=0.02, max=1.0, unit='m', doc='initial path spacing')
    lane_lookahead: float = param(
        2.5, min=0.0, max=20.0, unit='m', doc='a lane beside the route must be free this far'
    )
    lane_margin: float = param(
        0.05, min=0.0, max=1.0, unit='m', doc='gap of a free lane to every point beside the body'
    )
    max_lane_offset: float = param(
        1.0, min=0.0, max=5.0, unit='m', doc='the initial path moves this far beside the route'
    )
    heading_lookahead: float = param(
        0.6, min=0.1, max=5.0, unit='m', doc='the heading follows the route this far ahead'
    )
    kp_yaw: float = param(1.5, min=0.0, max=10.0, unit='1/s', doc='yaw rate per rad of error')
    plan_gain: float = param(
        1.0, min=0.0, max=5.0, unit='1/s', doc='speed back onto the plan per m off it (0: none)'
    )
    max_reverse_speed: float = param(
        0.0, min=0.0, max=1.0, unit='m/s', doc='backward along the route at most this fast'
    )
    max_solve_ms: float = param(
        250.0, min=1.0, max=5000.0, unit='ms', doc='a slower solve holds the robot (ok false)'
    )
    threads: int = param(2, min=1, max=16, doc='torch threads')
    own_avoidance: bool = param(
        True, doc="it passes obstacles itself; false: the follower's avoidance_mode runs too"
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        return ['d_min must not exceed d_max'] if self.d_min > self.d_max else []
