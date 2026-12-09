"""navigation/controller (JSON) and navigation/controller_plan, published by the follower."""

from __future__ import annotations

import json
import math

import numpy as np

from dharma_navigation.utils import outputs
from dharma_navigation.utils.outputs import FollowerOutputs


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class Controller:
    def __init__(self):
        self.planned, self.status = None, None


class FakeFollower:
    def __init__(self):
        self.controller, self.controller_name, self.active = Controller(), 'neupan', True
        self.tracker = None  # no route: path shift does not run


def outs() -> FollowerOutputs:
    out = FollowerOutputs.__new__(FollowerOutputs)
    out.controller, out.plan = Pub(), Pub()
    out.controllers = ['holonomic', 'neupan']
    out.controller_sent, out.controller_json = (None, -math.inf), ''
    out.plan_sent, out.plan_shown = -math.inf, False
    return out


def header():
    from std_msgs.msg import Header

    return Header(frame_id='map')


def test_the_controller_info_goes_out_on_a_change_throttled():
    out, follower = outs(), FakeFollower()
    follower.controller.status = {'solve_ms': np.float32(12.5), 'ok': True, 'min_distance': None}
    out.controller_outputs(follower, header(), 0.0)
    body = json.loads(out.controller.sent[-1].data)
    assert body == {
        'controllers': ['holonomic', 'neupan'],
        'controller': 'neupan',
        'status': {'solve_ms': 12.5, 'ok': True, 'min_distance': None},
        'path_shift': {'active': False, 'offset': 0.0, 'target': 0.0, 'limit': 0.0},
    }
    out.controller_outputs(follower, header(), 0.05)
    assert len(out.controller.sent) == 1, 'unchanged: not again'
    follower.controller.status = {'solve_ms': 13.0, 'ok': True, 'min_distance': 0.4}
    out.controller_outputs(follower, header(), 0.1)
    assert len(out.controller.sent) == 1, 'a status change waits for the period'
    out.controller_outputs(follower, header(), 0.1 + outputs.CONTROLLER_PERIOD_SEC)
    assert len(out.controller.sent) == 2
    follower.controller_name = 'holonomic'
    follower.controller.status = None
    out.controller_outputs(follower, header(), 0.31)
    assert json.loads(out.controller.sent[-1].data)['controller'] == 'holonomic', 'a switch: now'


def test_a_status_json_cannot_carry_is_none():
    out, follower = outs(), FakeFollower()
    follower.controller.status = {'solve_ms': float('nan')}
    out.controller_outputs(follower, header(), 0.0)
    assert json.loads(out.controller.sent[-1].data)['status'] is None


def test_the_plan_goes_out_while_active_and_an_empty_path_clears_it():
    out, follower = outs(), FakeFollower()
    out.controller_outputs(follower, header(), 0.0)
    assert out.plan.sent == [], 'no plan, nothing to clear'
    follower.controller.planned = np.array([[1.0, 2.0], [1.5, 2.5]])
    out.controller_outputs(follower, header(), 0.0)
    msg = out.plan.sent[-1]
    assert msg.header.frame_id == 'map' and len(msg.poses) == 2
    assert (msg.poses[1].pose.position.x, msg.poses[1].pose.position.y) == (1.5, 2.5)
    out.controller_outputs(follower, header(), 0.05)
    assert len(out.plan.sent) == 1, 'at most every PLAN_PERIOD_SEC'
    out.controller_outputs(follower, header(), 0.1)
    assert len(out.plan.sent) == 2
    follower.active = False
    out.controller_outputs(follower, header(), 0.12)
    assert len(out.plan.sent) == 3 and out.plan.sent[-1].poses == [], 'cleared at once'
    out.controller_outputs(follower, header(), 0.5)
    assert len(out.plan.sent) == 3, 'cleared once'


def test_path_shift_reports_whether_it_runs_its_offset_and_limit():
    """The app shows whether path shift passes obstacles and how far it has shifted the robot."""
    from rig import Rig, person
    from sim import route_of, straight_route

    rig = Rig(route_of(straight_route(0.0, 10.0)))
    rig.obstacles = person(3.0, 0.0)
    report = outputs.path_shift_info(rig.follower)
    assert report == {'active': True, 'offset': 0.0, 'target': 0.0, 'limit': 0.8}, 'route loaded'
    assert rig.follower.start(rig.pose)[0]
    rig.run(4.0)
    report = outputs.path_shift_info(rig.follower)
    shift = rig.follower.tracker.shift
    assert report['active'] and report['limit'] == 0.8
    assert abs(report['offset']) >= 0.3 and report['offset'] == round(shift.offset, 3)
    assert report['target'] == round(shift.target, 3) and abs(report['target']) >= 0.5
    shift.searching = True
    assert outputs.path_shift_info(rig.follower)['limit'] == 1.5, 'searching: search_offset'
    rig.follower.stop()
    assert outputs.path_shift_info(rig.follower)['offset'] == 0.0, 'no run: no offset'


def test_path_shift_is_not_active_under_a_controller_that_avoids_itself():
    from rig import Rig
    from sim import route_of, straight_route

    rig = Rig(route_of(straight_route(0.0, 10.0)))
    rig.follower.controller.avoids = True  # as NeuPAN with own_avoidance
    assert outputs.path_shift_info(rig.follower)['active'] is False
