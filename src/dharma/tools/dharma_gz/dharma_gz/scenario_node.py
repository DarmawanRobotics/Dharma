"""Trial people in Gazebo and the judge: moves them, measures how close the S10 comes."""

from __future__ import annotations

import json
import math
import os
import threading

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from dharma_gz.core.scenario import PARKED, RADIUS, SCENARIOS, hull_distance, kind

PEOPLE = ('person_0', 'person_1', 'person_2', 'person_3', 'child_0', 'foot_0')
NEAR = 0.10  # m: closer than this counts as a near miss


class ScenarioNode(Node):
    """Move the scenario's walkers (set_pose_vector) and judge the robot against them."""

    def __init__(self):
        super().__init__('sim_scenario')
        p = self.declare_parameter
        self.world = p('world', 'mall').value
        self.scenario = p('scenario', 'empty').value
        self.walkers = SCENARIOS[self.scenario]
        self.report = os.path.expanduser(p('report', '').value)
        self.gz = GzNode()
        self.robot = None  # (x, y, yaw) in the world, from Gazebo
        self.lock = threading.Lock()
        self.gz.subscribe(Pose_V, f'/world/{self.world}/dynamic_pose/info', self.on_poses)
        self.start = None
        self.clocks: dict[str, float] = {}  # walker -> sim time its clock started
        self.stats = {'scenario': self.scenario, 'collisions': 0, 'near_misses': 0,
                      'min_clearance': math.inf, 'events': [], 'travelled_m': 0.0}  # fmt: skip
        self.touching: dict[str, bool] = {}
        self.near: dict[str, bool] = {}
        self.last_robot = None
        self.pub = self.create_publisher(String, '/sim/judge', 10)
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.publish)
        self.place(dict.fromkeys(PEOPLE, PARKED))

    def on_poses(self, msg: Pose_V):
        """Keep the robot's ground-truth pose (Gazebo transport thread)."""
        for pose in msg.pose:
            if pose.name == 's10':
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    self.robot = (pose.position.x, pose.position.y, yaw)
                return

    def place(self, poses: dict):
        """Set the models' poses in one call."""
        req = Pose_V()
        for name, (x, y) in poses.items():
            pose = req.pose.add()
            pose.name = name
            pose.position.x, pose.position.y, pose.position.z = x, y, 0.0
            pose.orientation.w = 1.0
        self.gz.request(f'/world/{self.world}/set_pose_vector', req, Pose_V, Boolean, 200)

    def tick(self):
        """Move the walkers to their place now and judge the clearance (20 Hz)."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None:
            self.start = now
        with self.lock:
            robot = self.robot
        for w in self.walkers:  # a walker's clock starts when the robot passes its trigger
            if w.name not in self.clocks and (
                w.trigger_x is None or (robot and robot[0] >= w.trigger_x)
            ):
                self.clocks[w.name] = now
        t = now - self.start
        poses = {w.name: w.pose(now - self.clocks[w.name]) if w.name in self.clocks else PARKED
                 for w in self.walkers}  # fmt: skip
        if poses:
            self.place(poses)
        if robot is None:
            return
        if self.last_robot is not None:
            self.stats['travelled_m'] += math.hypot(robot[0] - self.last_robot[0],
                                                    robot[1] - self.last_robot[1])  # fmt: skip
        self.last_robot = robot
        for name, xy in poses.items():
            if xy == PARKED:
                continue
            gap = hull_distance(robot, xy) - RADIUS[kind(name)]
            self.stats['min_clearance'] = min(self.stats['min_clearance'], gap)
            self.edge(name, t, gap, robot)

    def edge(self, name: str, t: float, gap: float, robot):
        """Count a contact or a near miss once when it begins."""
        touching, near = gap <= 0.0, gap <= NEAR
        if touching and not self.touching.get(name):
            self.stats['collisions'] += 1
            self.stats['events'].append({'t': round(t, 1), 'what': 'collision', 'with': name,
                                         'robot': [round(v, 2) for v in robot]})  # fmt: skip
            self.get_logger().warning(f'COLLISION with {name} at t={t:.1f} s robot {robot}')
        elif near and not self.near.get(name) and not touching:
            self.stats['near_misses'] += 1
            self.stats['events'].append({'t': round(t, 1), 'what': 'near', 'with': name,
                                         'gap': round(gap, 3)})  # fmt: skip
        self.touching[name], self.near[name] = touching, near

    def publish(self):
        """Publish the judge's tally (and write it to the report file)."""
        out = dict(self.stats)
        out['min_clearance'] = (
            None if math.isinf(out['min_clearance']) else round(out['min_clearance'], 3)
        )
        out['travelled_m'] = round(out['travelled_m'], 2)
        text = json.dumps(out)
        self.pub.publish(String(data=text))
        if self.report:
            with open(self.report, 'w') as f:
                f.write(text + '\n')


def main(args=None):
    """Run the scenario and the judge."""
    rclpy.init(args=args)
    node = ScenarioNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
