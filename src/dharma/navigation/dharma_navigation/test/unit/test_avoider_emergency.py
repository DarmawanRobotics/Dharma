"""safety.avoider_emergency: under a controller that avoids itself, an emergency holds forward."""

from __future__ import annotations

from rig import Rig, S, is_zero, person
from sim import route_of, straight_route

from dharma_navigation.core.config.follower import FollowerConfig, SafetyConfig
from dharma_navigation.core.controllers.base import CONTROLLERS, Command, PathController
from dharma_utils.math import Pose2D


@CONTROLLERS.register('test_backing_avoider')
class BackingAvoider(PathController):
    """A stand-in for NeuPAN: it avoids itself and, with someone ahead, backs off and swerves."""

    avoids = True
    strafes = True
    speeds: list = []  # the speeds it was asked to plan at

    def compute(self, request):
        BackingAvoider.speeds.append(request.speed)
        return Command(-0.2, 0.1, 0.0)


def avoider_rig(avoider_emergency: bool) -> Rig:
    config = FollowerConfig(require_localization=False,
                            safety=SafetyConfig(avoider_emergency=avoider_emergency))  # fmt: skip
    rig = Rig(route_of(straight_route(0.0, 12.0)), config, pose=Pose2D(5.3, 0.0, 0.0),
              controller='test_backing_avoider')  # fmt: skip
    rig.obstacles = person(6.0, 0.0, r=0.05, n=8)  # in the emergency cone ahead
    rig.emergency_zone = (0.75, 60.0)
    assert rig.frontal() and rig.follower.start(rig.pose)[0]
    return rig


def test_an_avoider_backs_off_and_swerves_under_an_emergency():
    rig = avoider_rig(True)
    BackingAvoider.speeds.clear()
    rig.run(2.0)
    assert max(BackingAvoider.speeds) > 0.0  # it plans at the route's speed, not held at zero
    moving = [c for c in rig.commands if not is_zero(c)]
    assert moving, 'the avoider was held still'
    assert all(c.vx <= 0.0 for c in rig.commands)  # never toward what holds it
    assert any(c.vx < -0.05 for c in moving) and any(abs(c.vy) > 0.02 for c in moving)
    assert rig.pose.x < 5.3  # it backed off
    assert all(d.report.state is not S.BLOCKED for d in rig.decisions)


def test_off_an_emergency_holds_an_avoider_still():
    rig = avoider_rig(False)
    rig.run(0.5)  # within the retreat's wait: everything held
    assert all(is_zero(c) for c in rig.commands)
    assert rig.pose.x == 5.3
