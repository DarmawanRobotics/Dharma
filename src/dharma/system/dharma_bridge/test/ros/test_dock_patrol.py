"""dock_patrol with the stack: off the dock, the route, back onto it; refusals, ends, sessions."""

from __future__ import annotations

import time

from dock_fakes import FakeDocking
import pytest
from rclpy.parameter import Parameter
from site_fakes import SiteStack, reconnect
from std_srvs.srv import Trigger

from dharma_bridge.core.patrol import BATTERY, NO_POINT, NO_ROUTE, NOT_LOCALIZED, REMOTE
from dharma_bridge.core.sites import DOCKING, PATROL
from dharma_interfaces.msg import (
    ControlStatus,
    DockingStatus,
    LocalizationStatus,
    NavigationStatus,
    SiteStatus,
)
from dharma_interfaces.srv import SetPath
from dharma_utils.testing import wait_for

S = DockingStatus
ROWS = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.5, 5.0)]
LEAVING = 'dock patrol started: leaving the dock'
ROUTE_FIRST = 'dock patrol started: the route runs, then docking'
SET_PATH = ('set_path', ROWS, False, 'dock_patrol')  # the route as loaded, given again


class FakeFollower:
    """navigation/set_path, start, stop, pause and resume of the path follower, noted."""

    def __init__(self, rig):
        self.calls: list = []
        h = rig.helper
        with rig.paused():
            h.create_service(SetPath, 'navigation/set_path', self._on_set_path)
            for name in ('start', 'stop', 'pause', 'resume'):
                h.create_service(Trigger, f'navigation/{name}', self._answer(name))

    def driven(self) -> list:
        """Return the calls but navigation/pause (the bridge's charge watch makes it too)."""
        return [call for call in self.calls if call != 'pause']

    def _on_set_path(self, request, response):
        points = [(w.x, w.y, round(w.dwell_sec, 3)) for w in request.waypoints]
        self.calls.append(('set_path', points, request.process, request.source))
        response.success, response.message = True, f'route of {len(points)} points'
        return response

    def _answer(self, name: str):
        def answer(_request, response):
            self.calls.append(name)
            response.success, response.message = True, name
            return response

        return answer


class Patrol:
    """A bridge with docking_node, the follower and a site with a charging point and a route."""

    def __init__(self, stack: SiteStack):
        self.stack, self.rig = stack, stack.rig
        self.docking = FakeDocking(stack.rig, hz=10.0)
        self.follower = FakeFollower(stack.rig)
        self.commands = stack.rig.node._commands

    def site(self, point: bool = True):
        msg = SiteStatus(site='yard', sites=['yard'], has_charging_point=point)
        self.stack.routes.site_pub.publish(msg)
        assert wait_for(lambda: self.commands.sites.has_charging_point == point, 2.0)

    def localize(self):
        loc = LocalizationStatus(state=LocalizationStatus.LOCALIZED, source='tag')
        self.rig.localization.publish(loc)
        assert wait_for(lambda: self.rig.node._inputs.localization is not None, 2.0)

    def route(self):
        routes = self.stack.routes
        routes.write('yard_loop.csv', ROWS)
        routes.load_elsewhere('yard_loop.csv')  # the path loader remembers it
        routes.waypoints(ROWS)
        assert wait_for(lambda: len(self.commands.routes.waypoints) == len(ROWS), 2.0)

    def rest(self, docked: bool):
        """Put the robot on the dock, charging, or off it."""
        if docked:
            self.docking.set(S.DOCKED, 'docked: charging', True, 'charging')
        else:
            self.docking.set(S.IDLE, 'idle', False, 'idle')
        word = 'docked' if docked else 'idle'
        assert wait_for(lambda: self.word() == word, 2.0)
        self.stack.charge('charging' if docked else 'idle')

    def word(self) -> str:
        view = self.commands.docking.view(time.monotonic())
        return view.state if view is not None else ''

    def phase(self, pad, phase: str, message: str | None = None) -> dict:
        """Return the first state.dock_patrol in phase (with message)."""

        def where(state: dict) -> bool:
            patrol = state.get('dock_patrol', {})
            return patrol.get('phase') == phase and message in (None, patrol.get('message'))

        return self.rig.state(pad, where=where)['dock_patrol']


@pytest.fixture
def make(ros, request, tmp_path):
    made = []
    name = f'p{abs(hash(request.node.name)) % 10**8}'

    def build(docked: bool = True, ready: bool = True) -> Patrol:
        params = [
            Parameter('docking.patrol_settle_sec', value=0.5),
            Parameter('docking.patrol_wait_sec', value=5.0),
        ]
        stack = SiteStack(name, tmp_path, manager=False, routes=True, active='yard', params=params)
        made.append(stack)
        patrol = Patrol(stack)
        # the stack starts here: a loaded CI runner takes longer than 2 s (jazzy, main d28aca29)
        assert wait_for(lambda: patrol.commands.sites.site == 'yard', 10.0)
        stack.navigation('INACTIVE')
        patrol.rest(docked)
        if ready:
            patrol.site()
            patrol.localize()
            patrol.route()
        return patrol

    yield build
    for stack in made:
        stack.close()


def test_from_the_dock_through_the_route_back_onto_the_dock(make):
    patrol = make()
    stack, docking, follower = patrol.stack, patrol.docking, patrol.follower
    pad, welcome = patrol.rig.connect()
    assert 'dock_patrol' in welcome['commands']
    assert 'dock_patrol' not in patrol.rig.state(pad)
    assert stack.run(pad, 1, 'dock_patrol') == {'ok': True, 'id': 1, 'msg': LEAVING}
    assert docking.calls == ['undock']
    assert patrol.phase(pad, 'undocking')['route'] == 'yard_loop.csv'
    assert stack.run(pad, 2, 'nav_start') == {'ok': False, 'id': 2, 'msg': PATROL}
    assert stack.run(pad, 3, 'dock_patrol') == {'ok': False, 'id': 3, 'msg': PATROL}
    docking.set(S.UNDOCKING, "the robot's program leaves the dock", False, 'undocking')
    stack.charge('undocking')
    patrol.phase(pad, 'undocking', "the robot's program leaves the dock")
    docking.set(S.IDLE, 'undocked', False, 'idle')
    stack.charge('idle')
    # off the dock, the route not started yet: no site change in between
    assert stack.sites.busy(time.monotonic()) == PATROL
    assert follower.driven() == []
    assert wait_for(lambda: 'start' in follower.calls, 3.0)
    assert follower.driven() == [SET_PATH, 'resume', 'start']
    assert patrol.phase(pad, 'patrolling') == {
        'phase': 'patrolling', 'message': 'the route runs, then docking',
        'route': 'yard_loop.csv'}  # fmt: skip
    stack.navigation('FOLLOWING')
    assert stack.run(pad, 4, 'nav_pause')['ok'] and stack.run(pad, 5, 'nav_resume')['ok']
    stack.navigation('GOAL_REACHED')
    assert wait_for(lambda: docking.calls == ['undock', 'dock'], 2.0)
    docking.set(S.GOING, 'going to the charging point: 2.0 m')
    patrol.phase(pad, 'returning', 'going to the charging point: 2.0 m')
    docking.set(S.ALIGNING, 'aligning at the charging point')
    patrol.phase(pad, 'docking')
    docking.set(S.PROGRAM, "the robot's charging program runs", False, 'docking')
    docking.set(S.DOCKED, 'docked: charging', True, 'charging')
    assert patrol.phase(pad, 'docked') == {
        'phase': 'docked', 'message': 'docked: charging', 'route': 'yard_loop.csv'}  # fmt: skip
    assert docking.calls == ['undock', 'dock']
    assert follower.driven() == [SET_PATH, 'resume', 'start', 'resume']
    assert stack.sites.busy(time.monotonic()) == DOCKING  # docked, no dock patrol any more


def test_it_runs_on_after_the_session_ends(make):
    patrol = make(docked=False)
    stack, docking = patrol.stack, patrol.docking
    pad = stack.connect()
    assert stack.run(pad, 1, 'dock_patrol') == {'ok': True, 'id': 1, 'msg': ROUTE_FIRST}
    assert docking.calls == []  # off the dock: the route at once
    stack.navigation('FOLLOWING')
    pad = reconnect(stack)  # a Wi-Fi drop: the session that sent it ends
    assert patrol.phase(pad, 'patrolling')['route'] == 'yard_loop.csv'
    stack.navigation('GOAL_REACHED')
    assert wait_for(lambda: docking.calls == ['dock'], 2.0)
    docking.set(S.GOING, 'going to the charging point: 2.0 m')
    docking.set(S.DOCKED, 'docked: charging', True, 'charging')
    assert patrol.phase(pad, 'docked')['message'] == 'docked: charging'


def test_an_estop_ends_it_and_nothing_follows(make):
    patrol = make(docked=False)
    stack, docking, follower = patrol.stack, patrol.docking, patrol.follower
    pad = stack.connect()
    assert stack.run(pad, 1, 'dock_patrol')['ok']
    stack.navigation('FOLLOWING')
    patrol.rig.send(pad.command(2, 'estop'))
    assert patrol.phase(pad, 'failed')['message'] == 'e-stop engaged'
    assert wait_for(lambda: follower.driven()[-1:] == ['stop'], 2.0)  # the route ends too
    stack.navigation('GOAL_REACHED')
    time.sleep(0.5)
    assert docking.calls == []  # no docking after a STOP
    assert patrol.phase(pad, 'failed')['message'] == 'e-stop engaged'


def test_nav_stop_ends_it_while_docking_drives(make):
    patrol = make(docked=False)
    stack, docking, follower = patrol.stack, patrol.docking, patrol.follower
    pad = stack.connect()
    assert stack.run(pad, 1, 'dock_patrol')['ok']
    stack.navigation('FOLLOWING')
    stack.navigation('GOAL_REACHED')
    assert wait_for(lambda: docking.calls == ['dock'], 2.0)
    docking.set(S.ALIGNING, 'aligning at the charging point')
    patrol.phase(pad, 'docking')
    assert stack.run(pad, 2, 'nav_stop') == {'ok': True, 'id': 2, 'msg': 'stop'}
    assert patrol.phase(pad, 'cancelled')['message'] == 'ended by nav_stop'
    assert wait_for(lambda: docking.calls == ['dock', 'cancel'], 2.0)  # aligning stops too
    assert follower.driven()[-1] == 'stop'


def test_refused_up_front_with_the_reason(make):
    patrol = make(ready=False)
    stack, mux = patrol.stack, patrol.stack.mux
    pad = stack.connect()
    replies = []

    def refused(cid: int) -> str:
        answer = stack.run(pad, cid, 'dock_patrol')
        replies.append(answer['ok'])
        return answer['msg']

    assert refused(1) == NO_POINT
    patrol.site()
    assert refused(2) == NOT_LOCALIZED
    patrol.localize()
    assert refused(3) == NO_ROUTE
    patrol.route()
    held = NavigationStatus(state=NavigationStatus.INACTIVE, pause_reasons=['battery'])
    patrol.rig.nav.publish(held)
    assert wait_for(lambda: patrol.rig.node._inputs.nav.reasons == ('battery',), 2.0)
    assert refused(4) == BATTERY
    stack.navigation('INACTIVE')
    mux.mode, mux.source = ControlStatus.MODE_REMOTE, 'dashboard'
    mux.publish()
    assert wait_for(lambda: patrol.rig.node._inputs.control.mode == 'remote', 2.0)
    assert refused(5) == REMOTE
    assert replies == [False] * 5
    assert patrol.docking.calls == [] and patrol.follower.driven() == []
