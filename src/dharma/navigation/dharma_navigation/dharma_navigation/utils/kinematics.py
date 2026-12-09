"""The follower's configuration resolved for robot.kinematics, its controllers and modes."""

from __future__ import annotations

from dataclasses import replace

from rcl_interfaces.msg import SetParametersResult

from dharma_navigation.core.avoidance_modes import AVOIDANCE_MODES
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.kinematics import for_robot
from dharma_navigation.core.config.plugins import plugin_sections
from dharma_navigation.core.controllers import CONTROLLERS, ControllerLimits
from dharma_navigation.core.follower.fsm import Follower
from dharma_utils.config import ConfigError

CHECKED = ('controller', 'avoidance_mode')


class Kinematics:
    """Resolve empty defaults from robot.kinematics; refuse a parameter set that cannot work."""

    def __init__(self, node):
        self.node = node
        self.controllers = self.declare(CONTROLLERS)  # name -> live <name>.* parameters
        self.modes = self.declare(AVOIDANCE_MODES)
        node.add_on_set_parameters_callback(self.check)  # runs before the config is applied

    def declare(self, registry) -> dict:
        """Declare the <name>.* parameters of every plugin of registry; return them by name."""
        sections = plugin_sections(registry, FollowerConfig)
        return {name: self.node.declare_config(cls, f'{name}.') for name, cls in sections}

    def config(self, raw: FollowerConfig | None = None) -> FollowerConfig:
        """Return the configuration with the controller and avoidance mode for this robot."""
        return for_robot(raw or self.node.config.value, self.node.robot.value)

    def controller(self, name: str | None = None):
        """Build a path controller (default: the resolved one) with the robot's limits."""
        node = self.node
        name = name or self.config().controller
        lim = ControllerLimits.of(node.robot.value, 1.0 / node.config.control_rate)
        return CONTROLLERS.create(name, self.controllers[name].value, lim)

    def switch(self, follower: Follower, name: str):
        """Drive with another path controller; one that cannot be built leaves the old one."""
        try:
            controller = self.controller(name)
        except Exception as error:  # a plugin that fails to build (navigation/controller says)
            self.node.log.error(
                'path controller not built, keeping the active one', controller=name,
                active=follower.controller_name, error=str(error),
            )  # fmt: skip
            return
        follower.set_controller(name, controller)
        self.node.log.info('path controller switched', controller=name)

    def follower(self) -> Follower:
        """Build the follower: its controller, the parameters of every avoidance mode."""
        modes = {name: cfg.value for name, cfg in self.modes.items()}
        node = self.node
        return Follower(node.config.value, node.robot.value, self.controller(), modes)

    def check(self, params) -> SetParametersResult:
        """Refuse a controller or avoidance mode the robot's kinematics cannot use."""
        changed = {p.name: p.value for p in params if p.name in CHECKED}
        if changed:
            try:
                self.config(replace(self.node.config.value, **changed))
            except (ConfigError, TypeError) as error:
                return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)
