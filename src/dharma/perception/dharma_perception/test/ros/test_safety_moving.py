"""lidar_sector_node publishes perception/safety_moving with every safety_scan (moving on)."""

from __future__ import annotations

from test_lidar_sector_node import Rig, box, room

from dharma_interfaces.msg import SectorScan
from dharma_utils.testing import Collector, wait_for


def moving_rig() -> tuple[Rig, Collector]:
    rig = Rig(**{
        'visibility.enabled': True,
        'visibility.heads': ['livox_frame'],
        'visibility.elevation_min_deg': -7.0,
        'visibility.elevation_max_deg': 52.0,
        'visibility.heights': [0.5],
        'moving.enabled': True,
    })  # fmt: skip
    return rig, Collector(rig.helper, SectorScan, 'perception/safety_moving')


def test_the_moving_scan_shares_the_safety_scan_header_and_layout():
    rig, moving = moving_rig()
    try:
        assert wait_for(lambda: rig.node.count_subscribers('perception/safety_moving') > 0, 5.0)
        for _ in range(3):
            _, safety = rig.livox(room())
        assert wait_for(lambda: moving.last is not None, 5.0)
        assert wait_for(lambda: moving.last.header.stamp == safety.header.stamp, 5.0)
        last = moving.last
        assert last.header.frame_id == safety.header.frame_id == 'base_link'
        assert (last.angle_min, last.angle_increment) == (safety.angle_min, safety.angle_increment)
        assert len(last.ranges) == len(safety.ranges) and last.range_max == safety.range_max
        assert all(m >= s for m, s in zip(last.ranges, safety.ranges))  # never nearer
    finally:
        rig.close()


def test_one_moving_scan_per_safety_scan_and_blocked_where_it_is():
    rig, moving = moving_rig()
    try:
        assert wait_for(lambda: rig.node.count_subscribers('perception/safety_moving') > 0, 5.0)
        rig.livox(room())
        _, safety = rig.livox(box(2.0))  # nearly empty cloud: blind, every sector BLOCKED
        assert all(r == SectorScan.BLOCKED for r in safety.ranges)
        assert wait_for(lambda: moving.last.header.stamp == safety.header.stamp, 5.0)
        assert list(moving.last.ranges) == list(safety.ranges)
        stamps = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in moving.messages}
        published = {(s.header.stamp.sec, s.header.stamp.nanosec) for s in rig.safety.messages}
        assert published <= stamps  # every safety_scan had its moving scan
    finally:
        rig.close()


def test_moving_off_publishes_no_moving_scan():
    rig = Rig()
    try:
        topics = dict(rig.node.get_topic_names_and_types())
        assert not any(name.endswith('perception/safety_moving') for name in topics)
    finally:
        rig.close()
