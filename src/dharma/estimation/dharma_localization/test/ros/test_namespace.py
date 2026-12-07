"""The node in a namespace: its map, cloud, IMU and pose estimate are the names inside it."""

from __future__ import annotations

import pytest

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from harness import Harness  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import PointCloud2  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_utils.ros import LATCHED, SENSOR  # noqa: E402
from dharma_utils.testing import wait_for  # noqa: E402

LOCALIZED = LocalizationStatus.LOCALIZED
ROOT_AND_NAMESPACED = pytest.mark.parametrize(
    'namespace', ['', '/robot1'], ids=['root', 'namespaced']
)
GLOBAL_NAMES = ('/initialpose', '/map', '/livox/imu', '/cloud_registered_body')


@pytest.fixture
def start(tmp_path):
    """Start the node in a namespace; the harness is closed at the end of the test."""
    started = []

    def run(namespace: str, overrides: dict) -> Harness:
        values = {'sites_dir': str(tmp_path), 'leveling.window_sec': 0.3, **overrides}
        started.append(Harness('ns', values, namespace))
        return started[-1]

    yield run
    for harness in started:
        harness.close()


def room() -> OccupancyGrid:
    """Return a 2 m x 2 m map with one wall."""
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution, msg.info.width, msg.info.height = 0.1, 20, 20
    msg.info.origin.orientation.w = 1.0
    msg.data = [100] * 20 + [0] * 380
    return msg


@ROOT_AND_NAMESPACED
def test_pose_estimate_is_heard_in_the_namespace(start, namespace):
    """A10: initialpose is relative, so each robot gets the pose estimate of its own RViz."""
    loc = start(namespace, {'leveling.enabled': False})
    assert loc.bridge_up()
    publisher = loc.probe.create_publisher(PoseWithCovarianceStamped, loc.topic('initialpose'), 1)
    assert wait_for(lambda: publisher.get_subscription_count() > 0, 3.0)
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.pose.pose.position.x, pose.pose.pose.orientation.w = 1.0, 1.0
    publisher.publish(pose)
    assert wait_for(lambda: loc.state() == LOCALIZED, 3.0)
    assert loc.status.last.source == 'pose_estimate'


@ROOT_AND_NAMESPACED
def test_map_and_cloud_are_heard_in_the_namespace(start, namespace):
    """A10: map and a relative cloud topic resolve in the namespace: this robot's are used."""
    loc = start(namespace, {'scan_match.enabled': True, 'leveling.enabled': False})
    grid = loc.probe.create_publisher(OccupancyGrid, loc.topic('map'), LATCHED)
    cloud = loc.probe.create_publisher(PointCloud2, loc.topic('cloud_registered_body'), SENSOR)
    assert wait_for(lambda: grid.get_subscription_count() > 0, 3.0)
    assert wait_for(lambda: cloud.get_subscription_count() > 0, 3.0)
    grid.publish(room())
    assert wait_for(lambda: loc.node.scan_input.source.matcher is not None, 3.0)


@ROOT_AND_NAMESPACED
def test_imu_levels_odom_in_the_namespace(start, namespace):
    """A relative IMU topic resolves in the namespace: the IMU inside it levels odom."""
    loc = start(namespace, {})
    assert loc.bridge_up()
    assert loc.node.odometry.bridge.leveled


def test_tf_stays_global_for_a_namespaced_node(start):
    """/tf and /tf_static are shared by all robots: the bridge and map->odom are on them."""
    loc = start('/robot1', {'leveling.enabled': False, 'assume_start_origin': True})
    assert wait_for(lambda: loc.buffer.can_transform('map', 'base_link', Time()), 5.0)


def test_namespaced_node_listens_to_no_global_name(start):
    """Two robots do not collide: nothing of a namespaced node is on the root names."""
    loc = start('/robot1', {'scan_match.enabled': True})
    count = loc.probe.count_subscribers
    assert wait_for(lambda: count('/robot1/initialpose') == 1 and count('/robot1/map') == 1, 5.0)
    assert {name: count(name) for name in GLOBAL_NAMES} == dict.fromkeys(GLOBAL_NAMES, 0)
