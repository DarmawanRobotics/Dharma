"""lidar_sector_node publishes perception/safety_unseen next to safety_scan (visibility on)."""

from __future__ import annotations

from test_lidar_sector_node import Rig, room

from dharma_interfaces.msg import SectorScan
from dharma_utils.testing import Collector, wait_for


def unseen_rig(heads) -> tuple[Rig, Collector]:
    rig = Rig(**{
        'visibility.enabled': True,
        'visibility.heads': heads,
        'visibility.elevation_min_deg': -7.0,
        'visibility.elevation_max_deg': 52.0,
        'visibility.heights': [0.5],  # 0.55 m sensor, -7 deg: seen beyond 0.41 m
    })  # fmt: skip
    return rig, Collector(rig.helper, SectorScan, 'perception/safety_unseen')


def test_unseen_scan_shares_the_safety_scan_header_and_layout():
    rig, unseen = unseen_rig(['livox_frame'])
    try:
        assert wait_for(lambda: rig.node.count_subscribers('perception/safety_unseen') > 0, 5.0)
        for _ in range(3):
            _, safety = rig.livox(room())
        assert wait_for(lambda: unseen.last is not None, 5.0)
        assert wait_for(lambda: unseen.last.header.stamp == safety.header.stamp, 5.0)
        last = unseen.last
        assert last.header.frame_id == safety.header.frame_id
        assert (last.angle_min, last.angle_increment) == (safety.angle_min, safety.angle_increment)
        assert len(last.ranges) == len(safety.ranges) and last.range_max == safety.range_max
        assert min(last.ranges) > 0.0  # a Mid-360 seen all around: nothing BLOCKED
        assert max(last.ranges) >= last.range_max  # seen right from the body: no unseen space
    finally:
        rig.close()


def test_an_unknown_head_frame_reads_all_unseen_without_blocking_the_scans():
    rig, unseen = unseen_rig(['no_such_head'])
    try:
        _, safety = rig.livox(room())
        assert min(safety.ranges) > 0.0
        assert wait_for(lambda: unseen.last is not None, 5.0)
        assert set(unseen.last.ranges) == {SectorScan.BLOCKED}
    finally:
        rig.close()


def test_visibility_off_publishes_no_unseen_scan():
    rig = Rig()
    try:
        topics = dict(rig.node.get_topic_names_and_types())
        assert not any(name.endswith('perception/safety_unseen') for name in topics)
    finally:
        rig.close()
