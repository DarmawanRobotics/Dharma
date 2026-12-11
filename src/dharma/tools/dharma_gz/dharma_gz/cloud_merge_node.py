"""The S10's vendor LiDAR driver in Gazebo: two head clouds -> /LIDAR/POINTS in lidar_link."""

from __future__ import annotations

from array import array
import math
import threading

from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

from dharma_gz.core.cloud import (
    VENDOR_FIELDS,
    VENDOR_STEP,
    mount,
    pack_vendor,
    read_points,
    to_base,
)

PENDING = 3  # clouds kept per head while the other head's of the same update is due
GZ_TO_ROS_TYPE = 1  # gz PointCloudPacked datatypes are sensor_msgs/PointField's minus one


class CloudMergeNode(Node):
    """Read both heads straight from Gazebo transport and merge them like the vendor's rslidar.

    The clouds skip ros_gz_bridge: two 2 MB clouds through it and DDS came out at 4-5 Hz of 10.
    """

    def __init__(self):
        super().__init__('cloud_merge')
        p = self.declare_parameter
        self.frame = p('frame', 'lidar_link').value
        x = p('head_x', 0.268).value  # optical centres (s10_description + 0.044 m on the axis)
        z = p('head_z', 0.0007).value
        self.heads = {
            'front': mount(x, 0.0, z, math.pi / 2.0),
            'back': mount(-x, 0.0, z, -math.pi / 2.0),
        }
        # per head the last few clouds by stamp (ns): a head may run one update ahead of the other
        self.pending: dict[str, dict[int, tuple]] = {name: {} for name in self.heads}
        self.lock = threading.Lock()
        # best effort, depth 1: FAST-LIO and lidar_sector_node read it so; a reliable writer of a
        # 2.5 MB cloud waited on every slow reader and the cloud came at 4-5 Hz of 10
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PointCloud2, p('output', '/LIDAR/POINTS').value, sensor)
        # Gazebo's threads only hand the raw clouds over; one ROS timer merges and publishes
        # (merging and publishing on two transport threads at once crashed the node: SIGSEGV)
        self.inbox: list[tuple[str, bytes, list, int, int, int]] = []
        self.create_timer(0.01, self.drain)
        self.gz = GzNode()
        for name in self.heads:
            topic = p(f'{name}_topic', f'/s10/{name}_lidar/points').value
            self.gz.subscribe(PointCloudPacked, topic, lambda m, n=name: self.on_cloud(n, m))

    def on_cloud(self, name: str, msg: PointCloudPacked):
        """Queue one head's cloud (a Gazebo transport thread): copies, nothing else."""
        fields = [(f.name, f.offset, f.datatype + GZ_TO_ROS_TYPE) for f in msg.field]
        item = (name, bytes(msg.data), fields, msg.point_step, msg.header.stamp.sec,
                msg.header.stamp.nsec)  # fmt: skip
        with self.lock:
            self.inbox.append(item)
            del self.inbox[: -2 * PENDING * len(self.heads)]  # a stalled drain keeps the newest

    def drain(self):
        """Merge the queued clouds (the ROS thread); publish an update once both heads are in."""
        with self.lock:
            items, self.inbox = self.inbox, []
        for name, data, fields, step, sec, nsec in items:
            xyz, intensity, ring = read_points(data, fields, step)
            key = sec * 1_000_000_000 + nsec
            self.pending[name][key] = (to_base(xyz, self.heads[name]), intensity, ring)
            if not all(key in clouds for clouds in self.pending.values()):
                for clouds in self.pending.values():  # keep the last few updates of each head
                    for old in sorted(clouds)[:-PENDING]:
                        del clouds[old]
                continue
            parts = [clouds.pop(key) for clouds in self.pending.values()]
            for clouds in self.pending.values():  # older updates will never pair now
                for old in [k for k in clouds if k < key]:
                    del clouds[old]
            self.pub.publish(self.merged(parts, key * 1e-9, (sec, nsec)))

    def merged(self, parts, stamp: float, sec_nsec) -> PointCloud2:
        """Return one dense cloud of every head's points, stamped at the update."""
        xyz = np.concatenate([p[0] for p in parts])
        intensity = np.concatenate([p[1] for p in parts])
        ring = np.concatenate([p[2] for p in parts])
        out = PointCloud2()
        out.header.stamp.sec, out.header.stamp.nanosec = sec_nsec
        out.header.frame_id = self.frame
        out.height, out.width = 1, len(xyz)
        out.fields = [
            PointField(name=n, offset=o, datatype=d, count=1) for n, o, d in VENDOR_FIELDS
        ]
        out.is_bigendian, out.point_step, out.row_step = False, VENDOR_STEP, VENDOR_STEP * len(xyz)
        out.is_dense = True
        data = array('B')
        data.frombytes(pack_vendor(xyz, intensity, ring, stamp))  # bytes: checked byte by byte
        out.data = data
        return out


def main(args=None):
    """Run the merge node."""
    rclpy.init(args=args)
    node = CloudMergeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
