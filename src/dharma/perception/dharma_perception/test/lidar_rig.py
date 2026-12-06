"""lidar_sector_node with front and rear LiDAR mounts: the rig the multi-LiDAR tests share."""

from __future__ import annotations

import itertools
import math

from diagnostic_msgs.msg import DiagnosticArray
import numpy as np
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from dharma_interfaces.msg import SectorScan
from dharma_perception.lidar_sector_node import LidarSectorNode
from dharma_perception.utils.diagnostics import SCANS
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


def rigs():
    """Yield a builder of rigs; close them all afterwards (the body of a fixture)."""
    built = []

    def build(**params) -> Rig:
        built.append(Rig(**params))
        return built[-1]

    yield build
    for r in built:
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
