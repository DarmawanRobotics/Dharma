"""Messages <-> core types of the localization node."""

import math

from geometry_msgs.msg import PoseWithCovarianceStamped
import numpy as np
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from dharma_interfaces.msg import LocalizationStatus
from dharma_localization.core.localizer import Status
from dharma_utils.grid import GridSpec
from dharma_utils.math import Pose2D, yaw_from_quat
from dharma_utils.ros.convert import (
    planar_covariance,
    pose2d_to_pose,
    pose_to_pose2d,
    transform_stamped,
)
from dharma_utils.ros.time import to_sec

PLANAR = [0, 1, 5]
STATIC_QOS = QoSProfile(
    depth=1,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def status_msg(status: Status, stamp, frame: str) -> LocalizationStatus:
    """Return the LocalizationStatus message of a status."""
    msg = LocalizationStatus()
    msg.header.stamp, msg.header.frame_id = stamp, frame
    msg.state = status.state.value
    msg.source = status.source
    msg.sigma_xy = _finite_or_inf(status.sigma_xy)
    msg.sigma_yaw = _finite_or_inf(status.sigma_yaw)
    msg.since_correction = _finite_or_inf(status.since_correction)
    msg.message = status.message
    return msg


def _finite_or_inf(value: float) -> float:
    return float(value) if math.isfinite(value) else math.inf


def pose_msg(pose: Pose2D, cov3: np.ndarray, stamp, frame: str) -> PoseWithCovarianceStamped:
    """Return map->base as PoseWithCovarianceStamped (planar covariance)."""
    msg = PoseWithCovarianceStamped()
    msg.header.stamp, msg.header.frame_id = stamp, frame
    msg.pose.pose = pose2d_to_pose(pose)
    msg.pose.covariance = planar_covariance(cov3)
    return msg


def initial_pose(msg: PoseWithCovarianceStamped) -> tuple[Pose2D, np.ndarray, float]:
    """Return (pose, 3x3 covariance, stamp) of an RViz 2D Pose Estimate."""
    cov6 = np.asarray(msg.pose.covariance, dtype=float).reshape(6, 6)
    return pose_to_pose2d(msg.pose.pose), cov6[np.ix_(PLANAR, PLANAR)], to_sec(msg.header.stamp)


def imu_vectors(msg) -> tuple[float, np.ndarray, np.ndarray]:
    """Return (stamp, linear acceleration, angular velocity) of a sensor_msgs/Imu."""
    a, w = msg.linear_acceleration, msg.angular_velocity
    return to_sec(msg.header.stamp), np.array([a.x, a.y, a.z]), np.array([w.x, w.y, w.z])


def occupancy(msg, threshold: int) -> tuple[np.ndarray, GridSpec] | str:
    """Return (occupied cells, grid spec) of an OccupancyGrid, or why it is not usable."""
    info = msg.info
    q = info.origin.orientation
    if abs(yaw_from_quat(q.x, q.y, q.z, q.w)) > 1e-6:
        return 'rotated map origins are not supported'
    if info.width == 0 or info.height == 0 or len(msg.data) != info.width * info.height:
        return f'map data has {len(msg.data)} cells for {info.width} x {info.height}'
    data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
    spec = GridSpec(
        float(info.resolution),
        float(info.origin.position.x),
        float(info.origin.position.y),
        int(info.width),
        int(info.height),
    )
    return data >= threshold, spec


class StaticTransforms:
    """Latched /tf_static of this node that can be replaced (the bridge after a restart).

    StaticTransformBroadcaster keeps the first transform per child frame on Jazzy, so an
    updated bridge would never reach listeners; this publishes the whole set each time.
    """

    def __init__(self, node):
        self.node = node
        self.publisher = node.create_publisher(TFMessage, '/tf_static', STATIC_QOS)

    def send(self, transforms: list[tuple[np.ndarray, str, str]]):
        """Publish (matrix, parent, child) transforms as the complete static set."""
        stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(
            TFMessage(transforms=[transform_stamped(m, p, c, stamp) for m, p, c in transforms])
        )
