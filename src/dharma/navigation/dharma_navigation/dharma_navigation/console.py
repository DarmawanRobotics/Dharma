"""The navigation nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_navigation.core.avoidance import POLICIES
from dharma_navigation.core.avoidance_modes import AVOIDANCE_MODES
from dharma_navigation.core.config.avoidance import AvoidanceConfig
from dharma_navigation.core.config.docking import DockingConfig
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.loader import LoaderConfig
from dharma_navigation.core.config.planner import PlannerConfig
from dharma_navigation.core.config.plugins import plugin_sections
from dharma_navigation.core.controllers import CONTROLLERS


def nodes() -> dict:
    """Return every node with the configurations it declares, as the nodes declare them."""
    controllers = sections(CONTROLLERS, FollowerConfig)
    modes = sections(AVOIDANCE_MODES, FollowerConfig)
    policies = sections(POLICIES, AvoidanceConfig)
    configs = {
        'planner_node': [(PlannerConfig, '')],
        'path_loader_node': [(LoaderConfig, '')],
        'path_follower_node': [(FollowerConfig, ''), *controllers, *modes],
        'obstacle_avoidance_node': [(AvoidanceConfig, ''), *policies],
        'docking_node': [(DockingConfig, '')],
    }
    return {
        'package': 'dharma_navigation',
        'defaults': ['config/navigation_params.yaml'],
        'nodes': [{'node': n, 'section': 'Navigation', 'configs': c} for n, c in configs.items()],
    }


def sections(registry, owner: type) -> list[tuple[type, str]]:
    """Return (Config, '<name>.') of the plugins of registry, as the node declares them."""
    return [(cls, f'{name}.') for name, cls in plugin_sections(registry, owner)]
