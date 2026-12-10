"""The control mux for the Dharma console (menuconfig of dharma_console)."""

from __future__ import annotations

from dharma_control.core.config import FieldConfig, MuxConfig
from dharma_utils.safety import BlindConfig, KnownFreeConfig


def nodes() -> dict:
    """Return the control mux with the configurations it declares."""
    configs = [
        (MuxConfig, ''),
        (FieldConfig, 'field.'),
        (BlindConfig, 'blind.'),
        (KnownFreeConfig, 'known_free.'),
    ]
    return {
        'package': 'dharma_control',
        'defaults': ['config/control_params.yaml'],
        'nodes': [{'node': 'control_mux_node', 'section': 'Control', 'configs': configs}],
    }
