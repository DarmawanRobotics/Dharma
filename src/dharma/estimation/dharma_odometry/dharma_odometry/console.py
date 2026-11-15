"""The odometry nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_odometry.core.config import MonitorConfig, StillConfig


def nodes() -> dict:
    """Return every node with the configurations it declares."""
    configs = {
        'odometry_monitor_node': [(MonitorConfig, '')],
        'odometry_gate': [(StillConfig, '')],
        'fastlio_mapping_node': [],  # third-party: its parameters as found in the files
    }
    return {
        'package': 'dharma_odometry',
        'defaults': ['config/odometry_params.yaml', 'config/fast_lio.yaml'],
        'nodes': [{'node': n, 'section': 'Odometry', 'configs': c} for n, c in configs.items()],
    }
