"""Messages of the simulated robot from core values, and commands / obstacles from messages."""

from __future__ import annotations

import math

from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped
from geometry_msgs.msg import Twist as TwistMsg
from nav_msgs.msg import Odometry
import numpy as np
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Header

from dharma_sim.core.body import Twist
from dharma_utils.math import Pose2D
from dharma_utils.ros.convert import matrix_to_pose, planar_covariance, pose2d_to_pose
from dharma_utils.ros.time import to_stamp

INITIAL_POSE_SIGMA = (0.05, 0.05, math.radians(2.0))  # m, m, rad: as a tag in view


def header(stamp: float, frame: str) -> Header:
    """Return a header at stamp seconds."""
    return Header(stamp=to_stamp(stamp), frame_id=frame)


def twist_from_msg(msg: TwistMsg) -> Twist:
    """Return the planar command of a Twist; non-finite values are zero."""
    values = (msg.linear.x, msg.linear.y, msg.angular.z)
    return Twist(*(float(v) if math.isfinite(v) else 0.0 for v in values))


def obstacle_positions(msg: PoseArray) -> np.ndarray:
    """Return the finite (N, 2) map positions of a PoseArray."""
    xy = np.array([(p.position.x, p.position.y) for p in msg.poses], dtype=float).reshape(-1, 2)
    return xy[np.isfinite(xy).all(axis=1)]


def odometry_msg(
    stamp: float, frame: str, child: str, matrix: np.ndarray, velocity: tuple
) -> Odometry:
    """Return an Odometry with the pose of a 4x4 matrix and the twist (vx, vy, wz) in child."""
    msg = Odometry(header=header(stamp, frame), child_frame_id=child)
    if matrix is not None:
        msg.pose.pose = matrix_to_pose(matrix)
    msg.twist.twist.linear.x, msg.twist.twist.linear.y = float(velocity[0]), float(velocity[1])
    msg.twist.twist.angular.z = float(velocity[2])
    return msg


def imu_msg(stamp: float, frame: str, accel: np.ndarray, gyro: np.ndarray) -> Imu:
    """Return an Imu (accelerometer in g, as the Livox driver; no orientation)."""
    msg = Imu(header=header(stamp, frame))
    msg.orientation_covariance[0] = -1.0
    a, g = msg.linear_acceleration, msg.angular_velocity
    a.x, a.y, a.z = (float(v) for v in accel)
    g.x, g.y, g.z = (float(v) for v in gyro)
    return msg


def pose_stamped(stamp: float, frame: str, pose: Pose2D) -> PoseStamped:
    """Return a planar PoseStamped."""
    return PoseStamped(header=header(stamp, frame), pose=pose2d_to_pose(pose))


def initial_pose(stamp: float, frame: str, pose: Pose2D) -> PoseWithCovarianceStamped:
    """Return an initialpose message at a pose with the uncertainty of a tag fix."""
    msg = PoseWithCovarianceStamped(header=header(stamp, frame))
    msg.pose.pose = pose2d_to_pose(pose)
    msg.pose.covariance = planar_covariance(np.diag(np.square(INITIAL_POSE_SIGMA)))
    return msg


def battery_msg(stamp: float, charge: float, charging: bool = False) -> BatteryState:
    """Return a BatteryState of a charge in 0..1 (a 12S pack, 42-50 V), charging or not."""
    msg = BatteryState(header=header(stamp, ''))
    msg.percentage = float(charge)
    status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
    if charging:
        status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        if charge >= 1.0:
            status = BatteryState.POWER_SUPPLY_STATUS_FULL
    msg.power_supply_status = status
    msg.voltage = 42.0 + 8.0 * float(charge)
    msg.present = True
    return msg
