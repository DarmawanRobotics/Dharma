from __future__ import annotations

import numpy as np

from dharma_utils.config import build, entries
from dharma_utils.math import default_rng
from dharma_utils.robot import Body, Footprint, RobotProfile

GUARD = (0.44, 0.53, -0.07, 0.07, 0.30, 0.40)  # a LiDAR guard ahead of a 0.42 m front edge


def test_a_profile_without_parts_reaches_its_footprint():
    robot = RobotProfile()
    assert robot.body.parts().shape == (0, 6)
    assert robot.reach == robot.footprint


def test_the_reach_holds_every_part():
    robot = build(RobotProfile, {'robot.body.boxes': list(GUARD)}, 'robot.')
    foot = Footprint(front=0.42, rear=0.42, half_width=0.23)
    reach = foot.enclosing(robot.body)
    assert (reach.front, reach.rear, reach.half_width) == (0.53, 0.42, 0.23)
    wide = Body(boxes=(-0.6, -0.5, -0.3, 0.1, 0.0, 1.0))
    assert foot.enclosing(wide) == Footprint(front=0.42, rear=0.6, half_width=0.3)


def test_a_part_contains_points_by_height_above_the_floor():
    body = Body(boxes=GUARD)
    base_height = 0.29
    points = np.array([[0.5, 0.0, 0.06], [0.5, 0.0, -0.2], [0.6, 0.0, 0.06], [0.5, 0.1, 0.06]])
    assert body.contains(points, base_height).tolist() == [True, False, False, False]
    assert body.contains(points, base_height, margin=0.08).tolist() == [True, False, True, True]


def test_malformed_boxes_are_problems():
    assert Body(boxes=(1.0, 2.0)).validate() == ['boxes: 2 values, not a multiple of 6']
    flipped = Body(boxes=(0.5, 0.4, -0.1, 0.1, 0.0, 0.2))
    assert flipped.validate() == ['boxes: part 0 needs each min below its max']
    robot = RobotProfile(body=flipped)
    assert 'body.boxes: part 0 needs each min below its max' in robot.validate()


def test_footprint_grown_per_edge():
    grown = Footprint(front=0.4, rear=0.3, half_width=0.2).grown(0.1, 0.05, 0.02)
    assert (grown.front, grown.rear, round(grown.half_width, 3)) == (0.5, 0.35, 0.22)


def test_the_motion_checks_get_the_parts_from_the_body():
    robot = build(RobotProfile, {'robot.body.boxes': list(GUARD)}, 'robot.')
    assert robot.footprint.parts == GUARD[:4]  # the floor plane of every part
    assert len(robot.footprint.boxes()) == 1
    assert robot.footprint.reach_radius > robot.footprint.circumscribed_radius
    own = RobotProfile(footprint=Footprint(parts=(0.0, 1.0, 0.0, 1.0)))
    assert own.footprint.parts == ()  # robot.body is the one source, never the footprint
    assert RobotProfile(body=Body(boxes=(1.0, 2.0))).footprint.parts == ()  # malformed
    assert not any(e.name.startswith('footprint.parts') for e in entries(RobotProfile))


def test_contains_tests_only_the_points_near_the_parts_and_finds_the_same():
    bar, side = (-0.4, -0.33, -0.12, 0.12, 0.08, 0.17), (0.0, 0.1, 0.3, 0.5, 0.0, 0.2)
    body = Body(boxes=(*GUARD, *bar, *side))
    rng = default_rng(1)
    xyz = np.round(rng.uniform(-0.8, 0.8, (20000, 3)), 2)  # on the box faces too
    for margin in (0.0, 0.03):
        z = xyz[:, 2] + 0.29
        every = np.zeros(len(xyz), dtype=bool)
        for x0, x1, y0, y1, z0, z1 in body.parts():
            every |= (
                (xyz[:, 0] >= x0 - margin) & (xyz[:, 0] <= x1 + margin)
                & (xyz[:, 1] >= y0 - margin) & (xyz[:, 1] <= y1 + margin)
                & (z >= z0 - margin) & (z <= z1 + margin)
            )  # fmt: skip
        assert every.any() and np.array_equal(body.contains(xyz, 0.29, margin), every)
    assert not Body().contains(xyz, 0.29).any()
