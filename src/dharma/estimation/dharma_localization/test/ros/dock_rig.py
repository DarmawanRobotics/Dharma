"""A robot on its charging pile for the dock tests: odometry topic, charge_state, site manager."""

from __future__ import annotations

import contextlib
import re
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from harness import Records
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from dharma_interfaces.msg import LocalizationStatus, SiteStatus
from dharma_interfaces.srv import SetDockPose
from dharma_localization.core.carry import RESTART_ERROR
from dharma_localization.localization_node import LocalizationNode
from dharma_utils.math import Pose2D, angle_diff
from dharma_utils.ros import LATCHED, compat
from dharma_utils.ros.convert import matrix_to_pose, pose2d_to_pose
from dharma_utils.testing import Collector, Spinner, wait_for

ODOM = Pose2D(1.0, -0.5, 0.3)  # odom->base where the robot rests on its pile
DOCKED = Pose2D(2.0, 1.0, 0.4)  # lab's docked pose (map)
PERIOD = 0.02  # s between two odometry messages


class Driver(Node):
    """The robot driver: nav_msgs/Odometry on /robot/odom and a latched /robot/charge_state."""

    def __init__(self, name: str):
        super().__init__(name)
        self.lock = threading.Lock()
        self.pose, self.speed, self.silent = ODOM, 0.0, False
        self.odom = self.create_publisher(Odometry, '/robot/odom', 10)
        self.words = self.create_publisher(String, '/robot/charge_state', LATCHED)
        self.create_timer(PERIOD, self.publish)

    def say(self, word: str):
        self.words.publish(String(data=word))

    def move(self, dx: float = 0.0, dy: float = 0.0, dyaw: float = 0.0):
        """Shift odom->base in the odom frame (a drive away and back, with this drift)."""
        with self.lock:
            p = self.pose
            self.pose = Pose2D(p.x + dx, p.y + dy, p.yaw + dyaw)

    def restart(self):
        """Start the odometry over at the identity (a driver restart after its silence)."""
        with self.lock:
            self.pose, self.speed, self.silent = Pose2D(), 0.0, False

    def publish(self):
        with self.lock:
            if self.speed:
                self.pose = self.pose @ Pose2D(self.speed * PERIOD, 0.0, 0.0)
            pose, silent = self.pose, self.silent
        if silent:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.pose.pose = matrix_to_pose(pose.to_matrix())
        self.odom.publish(msg)


class SiteManager(Node):
    """site_manager_node as localization sees it: a latched site/status and site/set_dock_pose."""

    def __init__(self, name: str, serve: bool = True):
        super().__init__(name)
        self.requests: list = []
        self.status = self.create_publisher(SiteStatus, '/site/status', LATCHED)
        if serve:
            self.serve()

    def serve(self):
        """Offer /site/set_dock_pose (serve=False: not yet)."""
        self.create_service(SetDockPose, '/site/set_dock_pose', self.on_set)

    def publish(self, site: str = 'lab', pose: Pose2D | None = None, **held):
        """Publish site/status; held: what holds its frame (has_map, routes, tags, ...)."""
        msg = SiteStatus(site=site, sites=[site] if site else [], **held)
        if pose is not None:
            msg.has_dock_pose = True
            msg.dock_x, msg.dock_y, msg.dock_yaw = pose.x, pose.y, pose.yaw
        self.status.publish(msg)

    def on_set(self, request, response):
        self.requests.append((request.site, request.x, request.y, request.yaw))
        response.success, response.message = True, f'docked pose of {request.site} set'
        return response


def parameters(tmp_path, params: dict) -> list:
    """Return the overrides of a node with dock.enabled in mode topic (keys: a__b for a.b)."""
    values = {
        'sites_dir': str(tmp_path),
        'tags_file': str(tmp_path / 'lab' / 'tags.json'),
        'robot.odometry.mode': 'topic',
        'robot.odometry.rate_hz': 20.0,
        'assume_start_origin': True,
        'dock.enabled': True,
        'dock.settle_sec': 0.5,
        'dock.start_wait_sec': 3.0,
    }
    values.update({name.replace('__', '.'): value for name, value in params.items()})
    return [Parameter(name, value=value) for name, value in values.items()]


class Rig:
    """localization_node next to the driver, the site manager and a probe, spinning."""

    def __init__(self, tmp_path, name: str, word='charging', site='lab', pose=None, held=None,
                 serve=True, **params):  # fmt: skip
        compat.init()
        self.driver, self.site = Driver(f'{name}_driver'), SiteManager(f'{name}_site', serve)
        if word:
            self.driver.say(word)
        if site is not None:
            self.site.publish(site, pose, **(held or {}))
        self.node = LocalizationNode(parameter_overrides=parameters(tmp_path, params))
        self.records = Records()
        self.node.log.sinks.append(self.records)
        self.probe = Node(f'{name}_probe')
        self.status = Collector(self.probe, LocalizationStatus, '/localization/status', LATCHED)
        self.estimates = self.probe.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.restarts = self.probe.create_publisher(Empty, '/odometry/restarted', 1)
        executor = MultiThreadedExecutor(num_threads=6)
        for node in (self.node, self.driver, self.site, self.probe):
            executor.add_node(node)
        self.spinner = Spinner(executor)

    def source(self) -> str:
        return self.node.localizer.estimator.source

    def base(self) -> Pose2D | None:
        return self.node.localizer.estimator.base_pose()

    def at(self, pose: Pose2D, tol: float = 1e-6) -> bool:
        base = self.base()
        return (
            base is not None
            and base.distance(pose) < tol
            and abs(angle_diff(base.yaw, pose.yaw)) < tol
        )

    def message(self) -> str:
        last = self.status.last
        return '' if last is None else last.message

    def wait_source(self, source: str, timeout: float = 5.0) -> bool:
        return wait_for(lambda: self.source() == source, timeout)

    def trigger(self, name: str):
        client = self.probe.create_client(Trigger, name)
        return self.spinner.call(client, Trigger.Request())

    def estimate(self, pose: Pose2D):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose = pose2d_to_pose(pose)
        self.estimates.publish(msg)

    def close(self):
        self.spinner.stop()
        for node in (self.node, self.driver, self.site, self.probe):
            node.destroy_node()
        compat.try_shutdown()


def stays(condition, seconds: float) -> bool:
    """Return True when condition holds for the whole time."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if not condition():
            return False
        time.sleep(0.02)
    return True


def restart_odometry(r: Rig):
    """The driver restarts: a silence, the odometry over at the identity, odometry/restarted."""
    r.driver.silent = True
    time.sleep(0.6)
    r.driver.restart()
    time.sleep(0.1)
    r.restarts.publish(Empty())
    assert wait_for(lambda: r.records.find(RESTART_ERROR), 3.0)


@contextlib.contextmanager
def rigs(test_name: str, tmp_path):
    """Yield a function that starts rigs (word, site, pose, parameters); all closed at the end."""
    made = []
    name = re.sub(r'\W', '_', test_name)[:40]

    def make(**kwargs) -> Rig:
        made.append(Rig(tmp_path, name, **kwargs))
        return made[-1]

    try:
        yield make
    finally:
        for each in made:
            each.close()
