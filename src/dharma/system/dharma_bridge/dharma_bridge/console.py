"""The bridge node for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_bridge.core.config import BridgeConfig


def nodes() -> dict:
    """Return every node with the configurations it declares."""
    return {
        'package': 'dharma_bridge',
        'defaults': ['config/bridge_params.yaml'],
        'nodes': [{'node': 'bridge_node', 'section': 'Bridge', 'configs': [(BridgeConfig, '')]}],
    }
