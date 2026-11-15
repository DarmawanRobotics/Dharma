"""The localization nodes for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_localization.core.config import LocalizationConfig


def nodes() -> dict:
    """Return every node with the configurations it declares."""
    configs = {
        'localization_node': [(LocalizationConfig, '')],
    }
    return {
        'package': 'dharma_localization',
        'defaults': ['config/localization.yaml'],
        'nodes': [
            {'node': n, 'section': 'Localization', 'configs': c} for n, c in configs.items()
        ],
    }
