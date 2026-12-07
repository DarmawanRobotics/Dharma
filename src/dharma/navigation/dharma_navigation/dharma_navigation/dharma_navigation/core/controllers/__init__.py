"""Path controllers, registered in CONTROLLERS (entry point group 'dharma.controllers')."""

from __future__ import annotations

from dharma_navigation.core.controllers.base import (
    CONTROLLERS,
    Bias,
    Command,
    ControllerLimits,
    PathController,
    TrackRequest,
)
from dharma_navigation.core.controllers.holonomic import HolonomicController
from dharma_navigation.core.controllers.lqr import LqrController
from dharma_navigation.core.controllers.mppi import MppiController
from dharma_navigation.core.controllers.pid import PidController
from dharma_navigation.core.controllers.pure_pursuit import PurePursuitController
from dharma_navigation.core.controllers.stanley import StanleyController

__all__ = [
    'CONTROLLERS',
    'Bias',
    'Command',
    'ControllerLimits',
    'HolonomicController',
    'LqrController',
    'MppiController',
    'PathController',
    'PidController',
    'PurePursuitController',
    'StanleyController',
    'TrackRequest',
]
