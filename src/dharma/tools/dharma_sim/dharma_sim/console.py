"""The sim nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_sim.core.config import SimConfig


def nodes() -> dict:
    """Return every node with the configurations it declares."""
    configs = {
        'sim_robot_node': [(SimConfig, '')],
    }
    return {
        'package': 'dharma_sim',
        'defaults': ['config/sim.yaml'],
        'nodes': [{'node': n, 'section': 'Simulation', 'configs': c} for n, c in configs.items()],
    }
