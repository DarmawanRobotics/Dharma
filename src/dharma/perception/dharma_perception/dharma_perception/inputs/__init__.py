"""Input adapters by name in INPUTS (entry point group 'dharma_perception.inputs')."""

from __future__ import annotations

from dharma_perception.inputs.base import (
    INPUTS,
    AdapterUnavailableError,
    BlindInputError,
    Cloud,
    InputAdapter,
    InputError,
)

# The built-in adapters are entry points too, so importing this package needs no ROS message.
__all__ = [
    'INPUTS',
    'AdapterUnavailableError',
    'BlindInputError',
    'Cloud',
    'InputAdapter',
    'InputError',
]
