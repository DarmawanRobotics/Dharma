"""Input adapters: one per message type, from a sensor message to the points in its frame."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.coverage import Rays
from dharma_utils.plugins import Registry


class InputError(ValueError):
    """The message gives no usable cloud (malformed, truncated, wrong layout)."""


class BlindInputError(InputError):
    """The message is well formed but says its sensor measures nothing: scans BLOCKED at once."""


class AdapterUnavailableError(RuntimeError):
    """The message package an adapter subscribes is not installed."""


@dataclass(frozen=True)
class Cloud:
    """Header and valid points of one message, in the sensor frame."""

    frame_id: str
    stamp: float
    xyz: np.ndarray
    rays: Rays | None = None  # the azimuths a 2D scan's rays cover; None: all around
    planar: bool = False  # True: every point lies in the sensor's z = 0 plane (a 2D scanner)


class InputAdapter:
    """Reads one message type into a Cloud; built with the node's PerceptionConfig."""

    raw = False  # True: the subscription hands read() the serialized bytes

    def __init__(self, config: PerceptionConfig):
        self.config = config

    def message_type(self) -> type:
        """Return the message class to subscribe; raise AdapterUnavailableError when missing."""
        raise NotImplementedError

    def read(self, msg) -> Cloud:
        """Return the cloud of one message; raise InputError when it is not usable."""
        raise NotImplementedError


# Adapters a product adds without forking: an entry point in the group 'dharma_perception.inputs'
# naming an InputAdapter subclass; input.type selects it by name.
INPUTS: Registry[InputAdapter] = Registry('dharma_perception.inputs', InputAdapter)
