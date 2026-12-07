"""The odometry nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_odometry import methods
from dharma_odometry.core.config import MonitorConfig, StillConfig


def nodes() -> dict:
    """Return every node with the configurations it declares; estimators from the registry."""
    configs = {
        'odometry_monitor_node': [(MonitorConfig, '')],
        'odometry_gate': [(StillConfig, '')],
    }
    defaults = ['config/odometry_params.yaml']
    # third-party estimators of the registered methods: their parameters as found in the files
    for method in methods.discover().values():
        if method.estimator is not None and method.estimator.node not in configs:
            configs[method.estimator.node] = []
            defaults.append(method.estimator.params_file)  # absolute: joins to itself
    return {
        'package': 'dharma_odometry',
        'defaults': defaults,
        'nodes': [{'node': n, 'section': 'Odometry', 'configs': c} for n, c in configs.items()],
    }
