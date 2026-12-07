"""The health nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_health.core.config import HealthConfig


def nodes() -> dict:
    """Return every node with the configurations it declares."""
    configs = {
        'health_monitor_node': [(HealthConfig, '')],
    }
    return {
        'package': 'dharma_health',
        'defaults': ['config/health_params.yaml'],
        'nodes': [{'node': n, 'section': 'Health', 'configs': c} for n, c in configs.items()],
    }
