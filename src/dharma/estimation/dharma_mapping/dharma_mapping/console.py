"""The mapping nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_mapping.core.config import MapperConfig, RecorderConfig, SiteConfig


def nodes() -> dict:
    """Return every node with the configurations it declares."""
    configs = {
        'site_manager_node': [(SiteConfig, '')],
        'grid_mapper_node': [(MapperConfig, '')],
        'route_recorder_node': [(RecorderConfig, '')],
    }
    return {
        'package': 'dharma_mapping',
        'defaults': ['config/mapping_params.yaml'],
        'nodes': [{'node': n, 'section': 'Mapping', 'configs': c} for n, c in configs.items()],
    }
