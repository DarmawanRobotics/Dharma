"""field.steer_straight: a steering command whose translation the field stops turns in place."""

from __future__ import annotations

import numpy as np

from dharma_control.core.command import Command
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import FieldState, ProtectiveField
from dharma_control.core.scan import ScanState, ScanView
from dharma_utils.robot import Footprint, Limits, RobotProfile

FP = Footprint(front=0.42, rear=0.42, half_width=0.23)
LIM = Limits(max_accel=0.5, max_decel=0.5, max_yaw_accel=0.5, reaction_time=0.5)
SIZES = {'margin': 0.07, 'lateral_margin': 0.07, 'yaw_margin': 0.15, 'arc_extension': 'straight'}
STEER = ProtectiveField(
    RobotProfile(footprint=FP, limits=LIM), FieldConfig(steer_straight=True, **SIZES)
)


def corridor(half: float) -> ScanView:
    x = np.arange(-3.0, 6.0, 0.01)
    walls = [np.column_stack((x, np.full_like(x, side * half))) for side in (1.0, -1.0)]
    return ScanView(ScanState.OK, np.vstack(walls))


def test_a_steering_command_stopped_ahead_keeps_the_turn_room():
    """0.54 m aisle: the lane is refused, the turn alone would sweep the corners into the walls."""
    view = corridor(FP.half_width + 0.04)
    turn = STEER.limit(Command(0.0, 0.0, 0.15), view, False)
    assert turn.state is FieldState.STOP  # no room to turn in place
    steer = STEER.limit(Command(0.3, 0.0, 0.15), view, False)
    assert steer.command == turn.command  # before: the turn went on unchecked, 0.15 rad/s


def test_a_steering_command_that_moves_is_still_checked_along_its_arc_only():
    view = corridor(FP.half_width + 0.10)  # 0.66 m: the lane straight on is clear
    out = STEER.limit(Command(0.3, 0.0, 0.15), view, False).command
    assert out == Command(0.3, 0.0, 0.0)  # straight on, the turn does not fit
