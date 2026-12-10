"""visibility_mask: measured transmission mask per sensor head from recorded clouds."""

# ros2 run dharma_perception visibility_mask --bag BAG --topic /points \
#   --head front 0.224 0 0 0 -1.5707 3.14159 --head rear -0.224 0 0 0 -1.5707 0 \
#   --elevation 0 90 --range-min 0.2 --offset 0 0 0.044 --footprint 0.42 0.42 0.23 \
#   --base-height 0.29 --out masks/
# Record 10-30 s with the robot standing still indoors, walls within ~10 m all around and nobody
# near it: every beam that would meet the floor or a wall but never returns (off the robot) is
# blocked by a body part inside the driver's minimum range. Clouds in base_link (--npz: arrays
# x_<i>, y_<i>, z_<i>); a bag cloud in another frame needs --cloud-pose x y z roll pitch yaw.

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

from dharma_perception.core.config import VisibilityConfig
from dharma_perception.core.mask import build_mask
from dharma_perception.core.visibility import Head
from dharma_utils.math import make_transform, quat_from_rpy, transform_points
from dharma_utils.robot import Body, Footprint


def pose(values) -> np.ndarray:
    """Return the 4x4 transform of x y z roll pitch yaw."""
    v = [float(x) for x in values]
    return make_transform(v[:3], quat_from_rpy(*v[3:6]))


def npz_clouds(path: str, limit: int) -> list[np.ndarray]:
    """Return the clouds x_<i>, y_<i>, z_<i> of an .npz, in order."""
    with np.load(path) as data:
        count = sum(1 for k in data.files if k.startswith('x_'))
        return [
            np.column_stack((data[f'x_{i}'], data[f'y_{i}'], data[f'z_{i}']))
            for i in range(min(count, limit))
        ]


def bag_clouds(path: str, topic: str, limit: int) -> list[np.ndarray]:
    """Return up to limit PointCloud2 clouds of topic from a rosbag2."""
    try:
        import rosbag2_py
    except ImportError:
        sys.exit('visibility_mask: --bag needs rosbag2_py (source ROS 2), or use --npz')
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    from dharma_utils.ros.pointcloud import read_xyz

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    out = []
    while reader.has_next() and len(out) < limit:
        name, data, _ = reader.read_next()
        if name == topic:
            out.append(read_xyz(deserialize_message(data, PointCloud2)))
    return out


def parser() -> argparse.ArgumentParser:
    """Return the command line parser."""
    p = argparse.ArgumentParser(description=__doc__)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument('--npz', help='clouds in base_link: arrays x_<i>, y_<i>, z_<i>')
    src.add_argument('--bag', help='rosbag2 folder')
    p.add_argument('--topic', default='', help='PointCloud2 topic in the bag')
    p.add_argument('--cloud-pose', nargs=6, default=[0] * 6, help='base <- cloud frame')
    p.add_argument('--clouds', type=int, default=100, help='read at most this many clouds')
    p.add_argument('--head', nargs=7, action='append', required=True, metavar='V',
                   help='name x y z roll pitch yaw (base <- head)')  # fmt: skip
    p.add_argument('--elevation', nargs=2, type=float, default=[-90.0, 90.0], help='deg')
    p.add_argument('--range-min', type=float, default=0.1, help='m from the beam origin')
    p.add_argument('--offset', nargs=3, type=float, default=[0.0] * 3, help='beam origin')
    p.add_argument('--footprint', nargs=3, type=float, required=True, help='front rear half')
    p.add_argument('--margin', type=float, default=0.02, help='footprint margin (m)')
    p.add_argument('--base-height', type=float, required=True, help='m above the floor')
    p.add_argument('--boxes', nargs='*', type=float, default=[], help='robot.body.boxes')
    p.add_argument('--steps', nargs=2, type=float, default=[2.0, 2.0], help='el az bin (deg)')
    p.add_argument('--min-fraction', type=float, default=0.2, help='of clouds a bin returns in')
    p.add_argument('--min-region', type=int, default=6, help='fewer closed bins together: open')
    p.add_argument('--sky-deg', type=float, default=5.0, help='upward bins without a return')
    p.add_argument('--close-gaps-deg', type=float, default=2.0,
                   help='closed runs this short between open bins: opened (0: off)')  # fmt: skip
    p.add_argument('--out', required=True, help='folder for <name>.npz per head')
    return p


def main(argv=None) -> int:
    """Write one mask per head and print what each closes."""
    a = parser().parse_args(argv)
    if a.bag and not a.topic:
        sys.exit('visibility_mask: --bag needs --topic')
    clouds = npz_clouds(a.npz, a.clouds) if a.npz else bag_clouds(a.bag, a.topic, a.clouds)
    if not clouds:
        sys.exit('visibility_mask: no clouds read')
    cloud_pose = pose(a.cloud_pose)
    clouds = [transform_points(cloud_pose, c) for c in clouds]
    config = VisibilityConfig(
        elevation_min_deg=a.elevation[0],
        elevation_max_deg=a.elevation[1],
        range_min=a.range_min,
        optical_offset=tuple(a.offset),
    )
    heads = [Head.of_mount(pose(h[1:]), config) for h in a.head]
    foot = Footprint(*a.footprint).grown(a.margin, a.margin, a.margin)
    body = Body(boxes=tuple(a.boxes))
    problems = body.validate()
    if problems:
        sys.exit(f'visibility_mask: {"; ".join(problems)}')

    def on_robot(base):
        return foot.contains(base[:, :2]) | body.contains(base, a.base_height, a.margin)

    os.makedirs(a.out, exist_ok=True)
    for index, head in enumerate(a.head):
        mask, stats = build_mask(
            clouds, heads, index, on_robot, tuple(a.steps), a.min_fraction, a.sky_deg,
            a.min_region, a.close_gaps_deg,
        )  # fmt: skip
        path = os.path.join(a.out, f'{head[0]}.npz')
        mask.save(path, head=np.array(head[0]), clouds=np.array(len(clouds)))
        print(json.dumps({'head': head[0], 'file': path, **stats}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
