"""Off: follow the route and pass no obstacles."""

from __future__ import annotations

from dharma_navigation.core.avoidance_modes.base import AVOIDANCE_MODES, AvoidanceMode


@AVOIDANCE_MODES.register('off')
class OffMode(AvoidanceMode):
    """Track the route without avoidance; navigation/avoidance is not required."""

    needs_avoidance = False
