"""A measured robot for the mux tests: the MEASURED fields at the profile defaults, all set."""

from __future__ import annotations

from functools import reduce

from rclpy.parameter import Parameter

from dharma_utils.robot import MEASURED, RobotProfile


def measured_robot() -> list[Parameter]:
    """Return the robot.* parameters a moving node needs, at their default values."""
    profile = RobotProfile()
    return [
        Parameter(f'robot.{name}', value=float(reduce(getattr, name.split('.'), profile)))
        for name in MEASURED
    ]
