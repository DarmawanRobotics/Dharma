"""Parameter changes of the follower: controller, avoidance mode parameters, configuration."""

from __future__ import annotations

from dharma_navigation.core.config.follower import FollowerConfig
from dharma_navigation.core.config.kinematics import for_robot
from dharma_navigation.core.controllers.base import PathController
from dharma_navigation.core.follower.approach import FinalApproach
from dharma_navigation.core.follower.tracker import Tracker
from dharma_navigation.core.path.route import Route


class Settings:
    """Follower steps that apply new parameters, keeping the route (a mixin, like Phases)."""

    def set_controller(self, name: str, controller: PathController):
        """Switch the path controller, keeping the progress."""
        self.controller, self.controller_name = controller, name
        if self.tracker is not None:
            self.tracker.controller = controller
        controller.reset()

    def set_mode_config(self, name: str, config):
        """Take new parameters of an avoidance mode; the active one restarts on them."""
        self.mode_configs[name] = config
        if name == self.config.avoidance_mode:
            self._retrack()

    def configure(self, config: FollowerConfig):
        """Apply new parameters, keeping the route and the progress."""
        config = self.config = for_robot(config, self.robot)
        self.supervisor.configure(config)
        self.shaper.cruise = config.speed.cruise  # a live parameter: the hard cap follows it
        self.approach = FinalApproach(config.approach, self.robot.can_strafe)
        if self.tracker is not None:
            self._retrack()
            self.stops.config = config.approach

    def _tracker(self, route: Route) -> Tracker:
        """Return a tracker of route; the selected avoidance mode gets its parameters."""
        mode_config = self.mode_configs.get(self.config.avoidance_mode)
        return Tracker(route, self.robot, self.config, self.controller, mode_config)

    def _retrack(self):
        """Rebuild the tracker on the same route and progress (new parameters)."""
        if self.tracker is not None:
            old = self.tracker
            self.tracker = self._tracker(old.route)
            self.tracker.progress.reset(old.progress.s)
            # the controller's lane as counted, and a pause going on, carry over
            self.tracker.lane, self.tracker.stepped_at = old.lane, old.stepped_at
