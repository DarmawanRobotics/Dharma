"""The follower's configuration resolved for robot.kinematics, and its path controllers."""

from __future__ import annotations

from dataclasses import replace

from rcl_interfaces.msg import SetParametersResult

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.kinematics import for_robot
from dharma_navigation.core.controllers import CONTROLLERS, ControllerLimits
from dharma_utils.config import ConfigError

CHECKED = ('controller', 'avoidance_mode')


class Kinematics:
    """Resolve empty defaults from robot.kinematics; refuse a parameter set that cannot work."""

    def __init__(self, node):
        self.node = node
        node.add_on_set_parameters_callback(self.check)  # runs before the config is applied

    def config(self, raw: FollowerConfig | None = None) -> FollowerConfig:
        """Return the configuration with the controller and avoidance mode for this robot."""
        return for_robot(raw or self.node.config.value, self.node.robot.value)

    def controller(self, name: str | None = None):
        """Build a path controller (default: the resolved one) with the robot's limits."""
        node = self.node
        name = name or self.config().controller
        limits, strafe = node.robot.limits, node.robot.can_strafe
        period = 1.0 / node.config.control_rate
        lim = ControllerLimits(limits.max_vx, limits.max_vy if strafe else 0.0, limits.max_wz,
                               period)  # fmt: skip
        return CONTROLLERS.create(name, node.controller_configs[name].value, lim)

    def check(self, params) -> SetParametersResult:
        """Refuse a controller or avoidance mode the robot's kinematics cannot use."""
        changed = {p.name: p.value for p in params if p.name in CHECKED}
        if changed:
            try:
                self.config(replace(self.node.config.value, **changed))
            except (ConfigError, TypeError) as error:
                return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)
