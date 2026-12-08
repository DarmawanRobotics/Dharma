"""Docking at the active site's charging point: drive there, turn, run the robot's charging."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_utils.config import param

NAVIGATION = ('auto', 'planner', 'direct')


@dataclass(frozen=True)
class ChargingPointConfig:
    """docking_node charging_point.*: going, aligning, the robot's program, undocking."""

    navigation: str = param(
        'auto',
        choices=NAVIGATION,
        doc='planner: plan on the site map; direct: straight legs through the follower;'
        ' auto: planner when the site has a map',
    )
    staging_distance: float = param(
        1.0,
        min=0.0,
        max=5.0,
        unit='m',
        doc='the last leg runs straight onto the point along its heading from this far behind'
        ' it; 0: none',
    )
    direct_max_distance: float = param(
        15.0, min=0.5, max=200.0, unit='m', doc='direct: a longer path is refused'
    )
    call_timeout_sec: float = param(
        30.0,
        min=1.0,
        max=300.0,
        unit='s',
        doc='planner/go_to, navigation/set_path and navigation/start answer, and navigation'
        ' starts moving, within this',
    )
    going_timeout_sec: float = param(
        600.0, min=10.0, max=7200.0, unit='s', doc='going to the point takes at most this'
    )
    position_tolerance: float = param(
        0.25, min=0.02, max=2.0, unit='m', doc='navigation must end this close to the point'
    )
    yaw_tolerance_deg: float = param(
        5.0, min=0.5, max=45.0, unit='deg', doc='aligned within this of the point heading'
    )
    settle_sec: float = param(
        1.0,
        min=0.6,
        max=10.0,
        unit='s',
        doc='silence before and after the turn: longer than control_mux_node nav_timeout_sec'
        ' so the mux sends its one zero before the start_charge hooks',
    )
    kp_yaw: float = param(1.5, min=0.0, max=10.0, unit='1/s', doc='turn rate per rad of error')
    min_yaw_rate: float = param(
        0.1, min=0.0, max=3.0, unit='rad/s', doc='floor to beat the robot deadband'
    )
    max_yaw_rate: float = param(0.4, min=0.01, max=3.0, unit='rad/s', doc='turn rate cap')
    align_timeout_sec: float = param(
        30.0, min=1.0, max=600.0, unit='s', doc='aligning takes at most this'
    )
    pose_timeout_sec: float = param(
        1.0, min=0.05, max=10.0, unit='s', doc='an older localization/pose: not localized'
    )
    program_start_sec: float = param(
        20.0,
        min=1.0,
        max=600.0,
        unit='s',
        doc='after the start_charge hooks the robot leaves charge_state idle within this',
    )
    program_timeout_sec: float = param(
        300.0,
        min=0.0,
        max=3600.0,
        unit='s',
        doc='the robot reports charging within this; 0: docked once the hooks succeed (no limit'
        ' for a program taken over or started despite a failed answer)',
    )
    error_timeout_sec: float = param(
        30.0, min=0.0, max=600.0, unit='s', doc='charge_state error this long: failed'
    )
    undock_timeout_sec: float = param(
        120.0,
        min=1.0,
        max=3600.0,
        unit='s',
        doc='after the stop_charge hooks the robot reports idle within this',
    )
    undock_distance: float = param(
        0.0,
        min=0.0,
        max=3.0,
        unit='m',
        doc='then back straight away this far at undock.speed; 0: Dharma does not move (the'
        " robot's program leaves the dock)",
    )

    def validate(self) -> list[str]:
        """Return cross-field problems."""
        if self.min_yaw_rate > self.max_yaw_rate:
            return ['min_yaw_rate must not exceed max_yaw_rate']
        return []
