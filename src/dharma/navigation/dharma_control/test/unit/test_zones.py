from __future__ import annotations

import json
import math

import numpy as np
import pytest

from dharma_control.core.command import ZERO, Command
from dharma_control.core.config import FieldConfig
from dharma_control.core.field import FieldState, ProtectiveField
from dharma_control.core.scan import ScanState, ScanView
from dharma_control.core.zones import LIMITED, SEEN, STOP, distances, field_view, hull, levels
from dharma_utils.robot import RobotProfile

ROBOT = RobotProfile()
FIELD = ProtectiveField(ROBOT, FieldConfig())
FP = ROBOT.footprint


def ok(points) -> ScanView:
    return ScanView(ScanState.OK, np.asarray(points, dtype=float).reshape(-1, 2))


def inside(polygon: np.ndarray, point) -> bool:
    """Counter-clockwise convex polygon contains point."""
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        if (b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0]) < -1e-9:
            return False
    return True


@pytest.mark.parametrize('cmd', [Command(0.6, 0.0, 0.0), Command(-0.3, 0.0, 0.0)])
def test_a_point_ahead_is_marked_as_the_field_treats_it(cmd):
    """Along the motion: STOP where the field stops, LIMITED where it slows, SEEN where clear."""
    sign = 1.0 if cmd.vx > 0 else -1.0
    edge = FP.front if sign > 0 else FP.rear
    reach = distances(FIELD, cmd.speed, remote=False)
    for gap in np.arange(0.05, 4.0, 0.05):
        point = [[sign * (edge + gap), 0.0]]
        level = levels(FIELD, cmd, point, reach)[0]
        result = FIELD.limit(cmd, ok(point), remote=False)
        if abs(gap - reach[0]) < 0.03 or abs(gap - reach[1]) < 0.03:
            continue  # at a boundary: rounding
        if result.state is FieldState.STOP:
            assert level == STOP, gap
        elif result.state is FieldState.LIMITED:
            assert level == LIMITED, gap
        else:
            assert level == SEEN, gap


def test_zones_grow_with_the_speed_and_follow_the_heading():
    slow, fast = distances(FIELD, 0.2, False), distances(FIELD, 0.8, False)
    assert slow[0] == fast[0] and fast[1] > slow[1] >= slow[0] > 0.0
    view = field_view(FIELD, Command(0.0, 0.4, 0.0), ok([]), False, FieldState.CLEAR)
    assert view['heading'] == pytest.approx(math.pi / 2, abs=1e-3)
    zone = np.asarray(view['limited_zone'])
    assert inside(zone, (0.0, FP.half_width + view['limited'] - 0.05))
    assert not inside(zone, (FP.front + 0.3, 0.0))  # nothing ahead of a sideways motion


def test_a_standing_robot_has_rings_and_marks_what_would_stop_a_start():
    points = [[FP.front + 0.1, 0.0], [0.0, -(FP.half_width + 3.0)]]
    view = field_view(FIELD, ZERO, ok(points), False, FieldState.CLEAR)
    assert view['heading'] is None and view['stop'] == view['limited']
    ring = np.asarray(view['stop_zone'])
    assert all(inside(ring, p) for p in [(FP.front + 0.05, 0.0), (-FP.rear - 0.05, 0.0)])
    assert [p[2] for p in view['points']] == [STOP, SEEN]


def test_turning_marks_the_swept_ring():
    point = [[0.0, FP.half_width + 0.05]]
    cmd = Command(0.0, 0.0, 0.5)
    assert levels(FIELD, cmd, point, distances(FIELD, 0.0, False))[0] == STOP  # beside: stop
    far = [[FP.circumscribed_radius - 0.01, 0.0]]
    reach = (0.0, 0.0)
    assert levels(FIELD, cmd, far, reach)[0] == LIMITED


def test_off_and_stale_draw_no_zone_and_blind_sectors_are_listed():
    view = field_view(FIELD, Command(0.5, 0, 0), ok([[1.0, 0.0]]), True, FieldState.OFF)
    assert view['stop_zone'] == [] and view['points'] == [[1.0, 0.0, SEEN]]
    blind = ScanView(ScanState.BLIND, np.empty((0, 2)), 1, 'x', np.array([0.5]), 0.1, 36)
    view = field_view(FIELD, ZERO, blind, False, FieldState.BLIND)
    assert view['blind'] == [0.5] and view['sector'] == 0.1 and view['stop_zone']
    assert json.loads(json.dumps(view)) == view  # plain JSON


def test_hull_is_counter_clockwise():
    square = hull(np.array([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]]))
    assert len(square) == 4
    x, y = square[:, 0], square[:, 1]
    assert 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y) == pytest.approx(1.0)
