"""lidar_sector_node with the LiDARs of robot.sensors: merged, fail closed, each one named."""

from __future__ import annotations

import itertools
import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import numpy as np
import pytest
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Header

from dharma_interfaces.msg import SectorScan
from dharma_perception.core import slots
from dharma_perception.core.memory import NearField
from dharma_perception.lidar_sector_node import LidarSectorNode
from dharma_perception.utils.diagnostics import SCANS
from dharma_utils.config import ConfigError
from dharma_utils.math import make_transform, quat_from_rpy
from dharma_utils.ros import DharmaNode, compat
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.ros.time import to_stamp
from dharma_utils.testing import Collector, Spinner, wait_for

BASE_HEIGHT = 0.35
MOUNT_Z = 0.2
NAMES = itertools.count()
MOUNTS = {
    'front_lidar': make_transform((0.2, 0.0, MOUNT_Z)),
    'rear_lidar': make_transform((-0.2, 0.0, MOUNT_Z), quat_from_rpy(0.0, 0.0, math.pi)),
}


def room(radius: float = 3.0, n: int = 720) -> np.ndarray:
    """A round room around the sensor, 0.3 m above the floor (sensor frame)."""
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    z = 0.3 - BASE_HEIGHT - MOUNT_Z
    return np.column_stack((radius * np.cos(a), radius * np.sin(a), np.full(n, z)))


def box(x: float) -> np.ndarray:
    """A box face x m ahead of the sensor (sensor frame)."""
    z = 0.6 - BASE_HEIGHT - MOUNT_Z
    return np.array([[x, y, z] for y in np.linspace(-0.1, 0.1, 5)])


def lidar(name: str, frame: str, **fields) -> dict:
    """The robot.sensors.lidar.<name>. overrides of one PointCloud2 LiDAR."""
    section = {'topic': f'/test/{name}', 'frame': frame, **fields}
    return {f'robot.sensors.lidar.{name}.{k}': v for k, v in section.items()}


def two(**rear) -> dict:
    """front (required) and rear LiDARs; rear fields as given."""
    return {
        'robot.sensors.lidars': ['front', 'rear'],
        **lidar('front', 'front_lidar'),
        **lidar('rear', 'rear_lidar', **rear),
    }


class Rig:
    """lidar_sector_node with front and rear LiDAR mounts, a helper node and scan collectors."""

    def __init__(self, **params):
        compat.init()
        defaults = {'input.timeout_sec': 0.5, 'robot.base_height': BASE_HEIGHT}
        overrides = [Parameter(k, value=v) for k, v in {**defaults, **params}.items()]
        try:
            self.node = LidarSectorNode(parameter_overrides=overrides)
        except Exception:
            compat.try_shutdown()
            raise
        self.helper = DharmaNode(f'several_lidars_helper_{next(NAMES)}')
        statics = [(m, 'base_link', f) for f, m in MOUNTS.items()]
        statics.append((make_transform((1.0, 2.0, BASE_HEIGHT)), 'odom', 'base_link'))
        self.helper.tf_out.send_static(statics)
        self.safety = Collector(self.helper, SectorScan, 'perception/safety_scan')
        self.front = Collector(self.helper, SectorScan, 'perception/sector_scan')
        self.diagnostics = Collector(self.helper, DiagnosticArray, 'diagnostics')
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(self.helper)
        self.spinner = Spinner(executor)
        assert wait_for(
            lambda: (
                all(self.node.tf.static('base_link', f) is not None for f in MOUNTS)
                and self.node.tf.lookup('odom', 'base_link') is not None
            ),
            5.0,
        )

    def now(self) -> float:
        """The node clock (s)."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def cloud(self, points, frame: str, ago: float = 0.0) -> PointCloud2:
        """A cloud stamped ago s before now."""
        return xyz_cloud(Header(frame_id=frame, stamp=to_stamp(self.now() - ago)), points)

    def feed(self, index: int, msg) -> SectorScan:
        """Hand one cloud to the callback of LiDAR index; return the next safety scan."""
        count = len(self.safety.messages)
        self.node.on_input(msg, index)
        assert wait_for(lambda: len(self.safety.messages) > count, 2.0)
        return self.safety.last

    def close(self):
        """Stop spinning and shut down."""
        self.spinner.stop()
        self.helper.destroy_node()
        self.node.destroy_node()
        compat.try_shutdown()


@pytest.fixture
def make():
    """Build rigs; close them all afterwards."""
    rigs = []

    def build(**params) -> Rig:
        rigs.append(Rig(**params))
        return rigs[-1]

    yield build
    for r in rigs:
        r.close()


def blocked(scan: SectorScan) -> bool:
    """True when every sector is BLOCKED."""
    return len(scan.ranges) > 0 and all(r <= SectorScan.BLOCKED for r in scan.ranges)


def sector(scan: SectorScan, angle: float) -> float:
    """The range of the sector at angle (rad)."""
    i = int((angle - scan.angle_min) // scan.angle_increment) % len(scan.ranges)
    return scan.ranges[i]


def statuses(r: Rig) -> dict:
    """The statuses of the newest diagnostics array, by name."""
    arrays = list(r.diagnostics.messages)
    return {s.name: s for s in arrays[-1].status} if arrays else {}


def scans_level(r: Rig) -> int | None:
    """The level of the scans' status in the newest diagnostics array (None: not there)."""
    found = statuses(r).get(SCANS)
    return None if found is None else found.level


def test_two_publishers_merge_into_one_scan(make):
    """A box seen only by the front LiDAR and one only by the rear one are both in the scan."""
    r = make(**two())
    pubs = [r.helper.create_publisher(PointCloud2, f'/test/{n}', 10) for n in ('front', 'rear')]
    clouds = [np.vstack((room(), box(1.0))), np.vstack((room(), box(0.8)))]
    frames = ['front_lidar', 'rear_lidar']

    def both_seen() -> bool:
        for pub, points, frame in zip(pubs, clouds, frames):
            pub.publish(r.cloud(points, frame))
        scan = r.safety.last
        if scan is None or blocked(scan):
            return False
        return sector(scan, 0.0) < 1.5 and sector(scan, math.pi) < 1.5

    assert wait_for(both_seen, 10.0)
    scan = r.safety.last
    assert sector(scan, 0.0) == pytest.approx(1.2, abs=0.02)  # 1.0 ahead of the front mount
    assert sector(scan, math.pi) == pytest.approx(1.0, abs=0.02)  # 0.8 behind the rear mount


def test_a_silent_required_lidar_blocks_and_is_named(make):
    """rear stops: after input.timeout_sec every sector is BLOCKED, the reason names rear."""
    r = make(**two())
    assert blocked(r.feed(1, r.cloud(room(), 'rear_lidar')))  # front not heard yet
    assert not blocked(r.feed(0, r.cloud(room(), 'front_lidar')))
    wait_for(lambda: False, 0.7)
    assert blocked(r.feed(0, r.cloud(room(), 'front_lidar')))
    assert r.node.slots[1].state == slots.MISSING
    assert 'lidar rear: MISSING' in r.node.slots.blocked()


def test_a_silent_optional_lidar_does_not_block(make):
    """rear with required false stops: the front LiDAR alone keeps the scans."""
    r = make(**two(required=False))
    r.feed(1, r.cloud(room(), 'rear_lidar'))
    wait_for(lambda: False, 0.7)
    scan = r.feed(0, r.cloud(np.vstack((room(), box(1.0))), 'front_lidar'))
    assert not blocked(scan)
    assert sector(scan, 0.0) == pytest.approx(1.2, abs=0.02)


def test_a_waiting_required_lidar_blocks(make):
    """No cloud from rear yet: the front cloud alone does not release the scans."""
    r = make(**two())
    assert blocked(r.feed(0, r.cloud(room(), 'front_lidar')))
    assert 'lidar rear: WAITING' in r.node.slots.blocked()


def test_a_swapped_frame_id_blocks(make):
    """The front topic carries a rear_lidar header: WRONG_FRAME, BLOCKED, both frames named."""
    r = make(**two())
    r.feed(1, r.cloud(room(), 'rear_lidar'))
    assert blocked(r.feed(0, r.cloud(room(), 'rear_lidar')))
    assert r.node.slots[0].state == slots.WRONG_FRAME
    assert 'rear_lidar' in r.node.slots[0].detail and 'front_lidar' in r.node.slots[0].detail


@pytest.mark.parametrize(('ago', 'state'), [(2.0, slots.LATE), (-1.0, slots.CLOCK)])
def test_a_clock_offset_blocks(make, ago, state):
    """Stamps 2 s old or 1 s ahead of the clock: LATE or CLOCK, BLOCKED."""
    r = make(**two())
    r.feed(1, r.cloud(room(), 'rear_lidar'))
    assert blocked(r.feed(0, r.cloud(room(), 'front_lidar', ago=ago)))
    assert r.node.slots[0].state == state


def test_the_scan_stamp_is_the_oldest_used(make):
    """The scan carries the stamp of the oldest cloud merged into it."""
    r = make(**two())
    rear = r.cloud(room(), 'rear_lidar', ago=0.2)
    r.feed(1, rear)
    scan = r.feed(0, r.cloud(room(), 'front_lidar'))
    assert not blocked(scan)
    assert (scan.header.stamp.sec, scan.header.stamp.nanosec) == (
        rear.header.stamp.sec,
        rear.header.stamp.nanosec,
    )


def test_a_silent_optional_lidar_leaves_the_side_only_it_saw_blocked(make):
    """front sees only ahead, an optional rear goes silent: the rear sectors read BLOCKED."""
    r = make(**two(required=False))
    ahead = room()[room()[:, 0] > 0.5]  # the front LiDAR has returns ahead only
    r.feed(1, r.cloud(room(), 'rear_lidar'))
    assert sector(r.feed(0, r.cloud(ahead, 'front_lidar')), math.pi) > 2.5  # rear sees there
    wait_for(lambda: False, 0.7)
    scan = r.feed(0, r.cloud(ahead, 'front_lidar'))
    assert r.node.slots[1].state == slots.MISSING
    assert not blocked(scan)
    assert sector(scan, 0.0) > 2.5
    assert sector(scan, math.pi) <= SectorScan.BLOCKED
    assert sector(scan, math.radians(135.0)) <= SectorScan.BLOCKED


def test_an_optional_lidar_dropping_out_keeps_the_memory(make):
    """rear (newer stamps) leaves the merge: the older front cloud alone keeps the memory."""
    r = make(**two(required=False))
    r.feed(1, r.cloud(room(), 'rear_lidar'))
    assert not blocked(r.feed(0, r.cloud(np.vstack((room(), box(1.0))), 'front_lidar', ago=0.1)))
    remembered = len(r.node.pipeline.memory)
    r.feed(1, r.cloud(room(), 'front_lidar'))  # WRONG_FRAME: rear is left out
    assert r.node.slots[1].state == slots.WRONG_FRAME
    assert not blocked(r.feed(0, r.cloud(room(), 'front_lidar', ago=0.1)))
    assert len(r.node.pipeline.memory) >= remembered  # the box is still remembered


def test_each_lidar_has_its_status_on_diagnostics(make):
    """Every LiDAR is a status: front OK, a waiting required rear ERROR naming its state."""
    r = make(**two(), **{'input.timeout_sec': 5.0})  # front stays OK until the status
    r.feed(0, r.cloud(room(), 'front_lidar'))

    def statuses() -> dict:
        arrays = list(r.diagnostics.messages)
        return {s.name: s for s in arrays[-1].status} if arrays else {}

    assert wait_for(lambda: 'perception: lidar rear' in statuses(), 3.0)
    found = statuses()
    front, rear = found['perception: lidar front'], found['perception: lidar rear']
    assert front.level == DiagnosticStatus.OK and front.hardware_id == '/test/front'
    assert rear.level == DiagnosticStatus.ERROR and 'WAITING' in rear.message
    values = {v.key: v.value for v in rear.values}
    assert values['state'] == 'WAITING' and values['required'] == 'True'


def test_each_lidars_lowest_beam_reaches_its_filter(make):
    """front -15 deg, rear -30 deg: each cloud's near-field view is its own mount and beam."""
    r = make(**two(lowest_beam_deg=-30.0), **{'robot.sensors.lidar.front.lowest_beam_deg': -15.0})
    r.feed(0, r.cloud(room(), 'front_lidar'))
    r.feed(1, r.cloud(room(), 'rear_lidar'))
    for slot, frame, beam in zip(r.node.slots, MOUNTS, (-15.0, -30.0)):
        expected = NearField.of_mount(MOUNTS[frame], BASE_HEIGHT, math.radians(beam))
        assert slot.state == slots.OK and slot.filtered.view == expected


def test_no_lidar_described_blocks_and_names_the_parameter(make):
    """Empty robot.sensors.lidars and input.type '': BLOCKED scans, the reason names the list."""
    r = make(**{'input.type': '', 'input.timeout_sec': 0.2})
    assert r.safety.wait(count=2, timeout=3.0)
    assert blocked(r.safety.last)
    assert 'robot.sensors.lidars' in r.node.slots.blocked()
    assert wait_for(lambda: scans_level(r) == DiagnosticStatus.ERROR, 3.0)
    assert 'robot.sensors.lidars' in statuses(r)[SCANS].message


def test_only_optional_lidars_all_down_is_an_error_on_diagnostics(make):
    """One optional LiDAR, silent: every sector BLOCKED, so the scans' status is ERROR."""
    rear = {'robot.sensors.lidars': ['rear'], **lidar('rear', 'rear_lidar', required=False)}
    r = make(**rear, **{'input.timeout_sec': 0.2})
    assert r.safety.wait(count=2, timeout=3.0)
    assert blocked(r.safety.last)
    assert wait_for(lambda: scans_level(r) == DiagnosticStatus.ERROR, 3.0)
    assert statuses(r)['perception: lidar rear'].level == DiagnosticStatus.WARN
    pub = r.helper.create_publisher(PointCloud2, '/test/rear', 10)

    def heard() -> bool:
        pub.publish(r.cloud(room(), 'rear_lidar'))
        return scans_level(r) == DiagnosticStatus.OK

    assert wait_for(heard, 5.0)  # the LiDAR back: the scans' status returns to OK


def test_one_described_lidar_gives_the_scans_of_the_old_parameters():
    """One LiDAR in robot.sensors gives exactly the scans of the same LiDAR in input.*."""
    points = np.vstack((room(), box(1.0), box(1.7)[:2]))
    scans = []
    for params in (
        {'robot.sensors.lidars': ['main'], **lidar('main', 'front_lidar', lowest_beam_deg=-7.0)},
        {'input.type': 'pointcloud2', 'input.frame': 'front_lidar'},
    ):  # one after the other: both nodes publish on the same topics
        r = Rig(**params)
        try:
            scans.append(r.feed(0, r.cloud(points, 'front_lidar')))
        finally:
            r.close()
    assert list(scans[0].ranges) == list(scans[1].ranges)
    assert not blocked(scans[0])


def test_an_unknown_described_type_refuses_to_start_naming_its_field():
    """A LiDAR whose type no adapter provides stops the node, naming its type parameter."""
    with pytest.raises(ConfigError, match=r'robot\.sensors\.lidar\.rear\.type: .*velodyne_xyz'):
        Rig(**two(type='velodyne_xyz'))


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
