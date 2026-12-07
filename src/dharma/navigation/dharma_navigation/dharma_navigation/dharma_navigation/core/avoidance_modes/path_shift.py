"""Path shift: slide sideways around obstacles along an offset route (omni robots)."""

from __future__ import annotations

from dharma_navigation.core.avoidance_modes.base import AVOIDANCE_MODES, AvoidanceMode
from dharma_navigation.core.controllers.base import PathController


@AVOIDANCE_MODES.register('path_shift')
class PathShiftMode(AvoidanceMode):
    """Pass obstacles on a sideways offset of the route; needs a strafing controller."""

    needs_strafe = True

    def shifts(self, controller: PathController) -> bool:
        """Return True with a strafing controller (the tracker runs the path shift)."""
        return controller.strafes
