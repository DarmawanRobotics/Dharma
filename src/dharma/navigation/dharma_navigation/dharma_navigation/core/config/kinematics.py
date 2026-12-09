"""The follower's controller and avoidance mode from robot.kinematics (omni and diff only)."""

from __future__ import annotations

from dataclasses import replace

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_utils.config import ConfigError
from dharma_utils.robot import RobotProfile

# kinematics -> (controller, avoidance_mode) used where the configuration leaves them empty
DEFAULTS = {'omni': ('holonomic', 'path_shift'), 'diff': ('pure_pursuit', 'reactive')}


def for_robot(config: FollowerConfig, robot: RobotProfile) -> FollowerConfig:
    """Fill an empty controller or avoidance_mode from the kinematics; refuse what cannot work."""
    controller, mode = DEFAULTS[robot.kinematics]
    config = replace(
        config,
        controller=config.controller or controller,
        avoidance_mode=config.avoidance_mode or mode,
    )
    from dharma_navigation.core.avoidance_modes import AVOIDANCE_MODES
    from dharma_navigation.core.controllers import CONTROLLERS

    name = config.controller  # an unknown name: FollowerConfig.validate refuses it
    why = CONTROLLERS.get(name).unavailable() if name in CONTROLLERS else None
    if why:
        raise ConfigError([f'controller: {name} cannot run on this computer: {why}'])
    name = config.avoidance_mode  # an unknown name: FollowerConfig.validate refuses it
    if name in AVOIDANCE_MODES and AVOIDANCE_MODES.get(name).needs_strafe and not robot.can_strafe:
        usable = [n for n in AVOIDANCE_MODES.names() if not AVOIDANCE_MODES.get(n).needs_strafe]
        problem = (
            f'avoidance_mode: {name} slides sideways, {robot.kinematics} kinematics cannot;'
            f' use {" or ".join(usable)}, or leave it empty for the default'
        )
        raise ConfigError([problem])
    return config


def usable_controllers() -> list[str]:
    """Return the path controllers that can run on this computer, sorted."""
    from dharma_navigation.core.controllers import CONTROLLERS

    return [n for n in CONTROLLERS.names() if CONTROLLERS.get(n).unavailable() is None]
