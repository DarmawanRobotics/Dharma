"""dharma_gz core: the vendor cloud layout, the drive response, the judge's hull and the site."""

from __future__ import annotations

import math

import numpy as np
import pytest
import yaml

from dharma_gz.core.cloud import (
    VENDOR_DTYPE,
    VENDOR_STEP,
    mount,
    pack_vendor,
    read_points,
    to_base,
)
from dharma_gz.core.drive import Drive, DriveLimits
from dharma_gz.core.scenario import PARKED, SCENARIOS, Walker, hull_distance
from dharma_gz.core.site import SPAWN, overlay, routes, write_overlay, write_site


def test_vendor_layout_is_the_robots():
    # read on the robot: x 0, y 4, z 8, intensity 12 (float32), ring 16 (uint16), timestamp 18
    assert VENDOR_STEP == 26 and VENDOR_DTYPE.itemsize == 26
    assert [
        VENDOR_DTYPE.fields[n][1] for n in ('x', 'y', 'z', 'intensity', 'ring', 'timestamp')
    ] == [0, 4, 8, 12, 16, 18]


def test_read_drops_non_finite_and_pack_round_trips():
    fields = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 16, 7), ('ring', 24, 4)]
    raw = np.zeros(
        3,
        dtype=np.dtype(
            {
                'names': ['x', 'y', 'z', 'intensity', 'ring'],
                'formats': ['<f4'] * 4 + ['<u2'],
                'offsets': [0, 4, 8, 16, 24],
                'itemsize': 32,
            }
        ),
    )
    raw['x'] = [1.0, np.inf, 2.0]
    raw['ring'] = [5, 6, 7]
    xyz, intensity, ring = read_points(raw.tobytes(), fields, 32)
    assert len(xyz) == 2 and list(ring) == [5, 7]
    out = np.frombuffer(pack_vendor(xyz, intensity, ring, 12.5), dtype=VENDOR_DTYPE)
    assert list(out['x']) == [1.0, 2.0] and list(out['timestamp']) == [12.5, 12.5]


def test_heads_face_ahead_and_behind():
    front, back = mount(0.268, 0, 0, math.pi / 2), mount(-0.268, 0, 0, -math.pi / 2)
    axis = np.array([[0.0, 0.0, 1.0]])  # a head's own axis
    assert to_base(axis, front)[0] == pytest.approx([1.268, 0, 0])
    assert to_base(axis, back)[0] == pytest.approx([-1.268, 0, 0])


def test_drive_delays_clamps_and_ramps():
    drive = Drive(DriveLimits(accel=1.0, delay=0.15))
    drive.command(0.0, 5.0, 2.0, 0.0)  # clamped to 1.67 and 0.4
    assert drive.step(0.1, 0.1) == (0.0, 0.0, 0.0)  # still within the delay
    for i in range(20):
        vx, vy, _ = drive.step(0.15 + 0.1 * i, 0.1)
        drive.command(0.15 + 0.1 * i, 5.0, 2.0, 0.0)
    assert vx == pytest.approx(1.67) and vy == pytest.approx(0.4)
    assert drive.step(10.0, 0.1) != (0.0, 0.0, 0.0)  # the watchdog stops it, at the decel
    assert drive.step(12.0, 2.0) == (0.0, 0.0, 0.0)


def test_hull_distance_counts_the_guard_tip():
    robot = (0.0, 0.0, 0.0)
    assert hull_distance(robot, (1.0, 0.0)) == pytest.approx(0.47)  # the tip at 0.53
    assert hull_distance(robot, (0.0, 1.0)) == pytest.approx(0.77)
    assert hull_distance(robot, (0.0, 0.0)) < 0.0  # inside
    turned = (1.0, 1.0, math.pi / 2)
    assert hull_distance(turned, (1.0, 2.0)) == pytest.approx(0.47)


def test_walker_waits_walks_and_parks():
    w = Walker('person_0', [(0.0, 0.0, 1.0), (2.0, 0.0, 1.0)], speed=1.0, start=5.0)
    assert w.pose(1.0) == PARKED
    assert w.pose(5.5) == (0.0, 0.0)
    assert w.pose(7.0) == pytest.approx((1.0, 0.0))
    assert w.pose(30.0) == (2.0, 0.0)  # no loop: it stays at the last waypoint
    looping = Walker('p', [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)], speed=1.0, loop=True)
    assert looping.pose(3.0) == pytest.approx((1.0, 0.0))  # on its way back
    assert all(name in ('empty',) or SCENARIOS[name] for name in SCENARIOS)


def test_site_routes_start_at_the_map_origin(tmp_path):
    aisle = routes()['aisle']
    assert aisle[0][:2] == pytest.approx((-15.0 - SPAWN[0], 0.0))
    root = write_site(str(tmp_path), 'mall')
    assert sorted(p.name for p in (tmp_path / 'mall' / 'routes').iterdir()) == [
        'aisle.csv',
        'loop.csv',
    ]
    assert root.endswith('mall')


def test_overlay_puts_extra_on_top(tmp_path):
    path = write_overlay(
        str(tmp_path / 'o.yaml'), '/s10', {'path_follower_node': {'controller': 'neupan'}}
    )
    with open(path) as f:
        data = yaml.safe_load(f)
    follower = data['/**/path_follower_node']['ros__parameters']
    assert follower['controller'] == 'neupan' and follower['control_rate'] == 10.0
    masks = overlay('/s10')['/**/lidar_sector_node']['ros__parameters']['visibility.masks']
    assert masks[0] == '/s10/visibility/front_lidar_link.npz'
