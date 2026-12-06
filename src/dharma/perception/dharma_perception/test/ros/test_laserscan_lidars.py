"""lidar_sector_node with LaserScan LiDARs of robot.sensors: 2D scanners, fail closed."""

from __future__ import annotations

import math

from lidar_rig import Rig, blocked, lidar, rigs, sector
import numpy as np
import pytest
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header

from dharma_interfaces.msg import SectorScan
from dharma_perception.core import slots
from dharma_utils.ros.time import to_stamp


@pytest.fixture
def make():
    """Build rigs; close them all afterwards."""
    yield from rigs()


def laserscan(r: Rig, frame: str, degrees: float = 360.0, ranges=None) -> LaserScan:
    """A LaserScan of the room over degrees centred ahead of the sensor, 0.5 deg per ray."""
    n = round(degrees * 2.0)
    ranges = np.full(n, 3.0) if ranges is None else ranges
    return LaserScan(
        header=Header(frame_id=frame, stamp=to_stamp(r.now())),
        angle_min=-math.radians(degrees) / 2.0, angle_increment=math.radians(0.5),
        range_min=0.1, range_max=30.0, ranges=[float(x) for x in ranges],
    )  # fmt: skip


def scanner(name: str, frame: str, **fields) -> dict:
    """The robot.sensors.lidar.<name>. overrides of one described LaserScan LiDAR."""
    return lidar(name, frame, type='laserscan', **fields)


def test_a_described_laserscan_lidar_sees_a_box_and_an_empty_scan_blocks(make):
    """robot.sensors with type laserscan: a box reaches the safety scan, all inf blocks."""
    r = make(**{'robot.sensors.lidars': ['front'], **scanner('front', 'front_lidar')})
    ranges = np.full(720, 3.0)
    ranges[357:364] = 1.0  # angle 0 is index 360
    scan = r.feed(0, laserscan(r, 'front_lidar', ranges=ranges))
    assert not blocked(scan)
    assert sector(scan, 0.0) == pytest.approx(1.2, abs=0.02)  # 1.0 ahead of the front mount
    assert blocked(r.feed(0, laserscan(r, 'front_lidar', ranges=np.full(720, math.inf))))
    assert r.node.slots[0].state == slots.BLIND


def test_the_sectors_a_270_deg_scanner_does_not_see_are_blocked(make):
    """A 270 deg scanner ahead: the sectors behind the robot are BLOCKED, not free."""
    r = make(**{'robot.sensors.lidars': ['front'], **scanner('front', 'front_lidar')})
    scan = r.feed(0, laserscan(r, 'front_lidar', 270.0))
    assert not blocked(scan)
    assert sector(scan, math.pi) <= SectorScan.BLOCKED
    assert sector(scan, math.radians(150.0)) <= SectorScan.BLOCKED
    assert sector(scan, 0.0) > 2.5 and sector(scan, math.radians(120.0)) > 2.5
    assert min(r.front.last.ranges) > SectorScan.BLOCKED  # the front scan is within the 270 deg


def test_an_optional_rear_scanner_that_goes_blind_leaves_the_rear_blocked(make):
    """Front and optional rear 180 deg scanners: the rear blind, the rear sectors BLOCKED."""
    r = make(**{
        'robot.sensors.lidars': ['front', 'rear'], **scanner('front', 'front_lidar'),
        **scanner('rear', 'rear_lidar', required=False),
    })  # fmt: skip
    r.feed(1, laserscan(r, 'rear_lidar', 180.0))
    scan = r.feed(0, laserscan(r, 'front_lidar', 180.0))
    assert all(x > SectorScan.BLOCKED for x in scan.ranges)
    r.feed(1, laserscan(r, 'rear_lidar', 180.0, np.full(360, math.inf)))
    scan = r.feed(0, laserscan(r, 'front_lidar', 180.0))
    assert r.node.slots[1].state == slots.BLIND
    assert not blocked(scan)
    assert sector(scan, math.pi) <= SectorScan.BLOCKED
    assert sector(scan, 0.0) > 2.5


def test_a_scan_plane_outside_the_height_band_blocks(make):
    """The scan plane 0.55 m above the floor, filter.height_min 0.6: every sector BLOCKED."""
    r = make(**{
        'robot.sensors.lidars': ['front'], **scanner('front', 'front_lidar'),
        'filter.height_min': 0.6,
    })  # fmt: skip
    assert blocked(r.feed(0, laserscan(r, 'front_lidar')))
    assert 'filter.height_min' in r.node.slots.blocked()


@pytest.mark.parametrize('invalid', [math.nan, 0.0])
def test_a_block_of_rays_without_a_valid_range_leaves_its_sectors_blocked(make, invalid):
    """NaN (REP 117: invalid) or 0 rays ahead, a cover on the window: those sectors BLOCKED."""
    r = make(**{'robot.sensors.lidars': ['front'], **scanner('front', 'front_lidar')})
    ranges = np.full(720, 3.0)
    ranges[340:381] = invalid  # -10 .. +10 deg; angle 0 is index 360
    scan = r.feed(0, laserscan(r, 'front_lidar', ranges=ranges))
    assert not blocked(scan)
    assert sector(scan, 0.0) <= SectorScan.BLOCKED
    assert sector(scan, math.radians(90.0)) > 2.5 and sector(scan, math.pi) > 2.5


def test_a_single_invalid_ray_does_not_block_its_sectors(make):
    """One NaN ray (a speck of dust): the other rays of its sectors still see, nothing BLOCKED."""
    r = make(**{'robot.sensors.lidars': ['front'], **scanner('front', 'front_lidar')})
    ranges = np.full(720, 3.0)
    ranges[[360, 365]] = math.nan  # on the edge of two sectors (0 deg) and inside one
    scan = r.feed(0, laserscan(r, 'front_lidar', ranges=ranges))
    assert min(scan.ranges) > SectorScan.BLOCKED
    assert min(r.front.last.ranges) > SectorScan.BLOCKED
