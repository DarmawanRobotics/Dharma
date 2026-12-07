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
    if config.avoidance_mode == 'path_shift' and not robot.can_strafe:
        problem = (
            f'avoidance_mode: path_shift slides sideways, {robot.kinematics} kinematics cannot;'
            ' use reactive or off, or leave it empty for the default'
        )
        raise ConfigError([problem])
    return config
