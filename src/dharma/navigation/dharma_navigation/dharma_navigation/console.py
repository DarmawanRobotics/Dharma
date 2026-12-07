"""The navigation nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dataclasses import fields

from dharma_navigation.core.avoidance import POLICIES
from dharma_navigation.core.config.avoidance import AvoidanceConfig
from dharma_navigation.core.config.docking import DockingConfig
from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.loader import LoaderConfig
from dharma_navigation.core.config.planner import PlannerConfig
from dharma_navigation.core.controllers import CONTROLLERS


def nodes() -> dict:
    """Return every node with the configurations it declares, as the nodes declare them."""
    builtin = {f.name for f in fields(AvoidanceConfig)}
    controllers = [(CONTROLLERS.get(n).Config, f'{n}.') for n in CONTROLLERS.names()]
    policies = [(POLICIES.get(n).Config, f'{n}.') for n in POLICIES.names() if n not in builtin]
    configs = {
        'planner_node': [(PlannerConfig, '')],
        'path_loader_node': [(LoaderConfig, '')],
        'path_follower_node': [(FollowerConfig, ''), *controllers],
        'obstacle_avoidance_node': [(AvoidanceConfig, ''), *policies],
        'docking_node': [(DockingConfig, '')],
    }
    return {
        'package': 'dharma_navigation',
        'defaults': ['config/navigation_params.yaml'],
        'nodes': [{'node': n, 'section': 'Navigation', 'configs': c} for n, c in configs.items()],
    }
