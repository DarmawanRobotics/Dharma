"""Reactive: obstacle_avoidance_node bends the controller's command."""

from __future__ import annotations

from dataclasses import replace

from dharma_navigation.core.avoidance.base import AvoidanceOut
from dharma_navigation.core.avoidance_modes.base import AVOIDANCE_MODES, AvoidanceMode
from dharma_navigation.core.controllers.base import Bias, Command, PathController, TrackRequest


@AVOIDANCE_MODES.register('reactive')
class ReactiveMode(AvoidanceMode):
    """Apply the heading and yaw-rate biases, the speed scale and the sideways push."""

    def command(
        self, controller: PathController, request: TrackRequest, avoidance: AvoidanceOut | None
    ) -> Command:
        """Return the controller's command bent by navigation/avoidance (if any)."""
        if avoidance is None:
            return controller.update(request)
        bias = Bias(avoidance.heading_offset, avoidance.yaw_rate_bias)
        command = controller.update(replace(request, bias=bias))
        command = command.scaled(avoidance.velocity_scale)
        push = avoidance.lateral_bias
        if self.robot.can_strafe and push:
            command = Command(command.vx, command.vy + push, command.wz)
        return command
