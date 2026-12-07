"""IMU messages in the estimator body axes, rotated by the TF of the IMU frame."""

from __future__ import annotations

from sensor_msgs.msg import Imu

from dharma_odometry.core.still import imu_frames, to_body


class ImuAxes:
    """Rotate IMU samples from their frame into robot.odometry.urdf_frame (empty: as they are)."""

    def __init__(self, node):
        robot = node.declare_robot().value
        sensors = node.declare_sensors()
        name = robot.odometry.imu
        self.node = node
        self.body = robot.odometry.urdf_frame
        self.frame = sensors.imu(name).frame if name else ''
        self.error = ''

    def sample(self, msg: Imu) -> tuple | None:
        """Return (gyro, acc) in the body axes, or None while the TF of the frame is missing."""
        w, a = msg.angular_velocity, msg.linear_acceleration
        gyro, acc = (w.x, w.y, w.z), (a.x, a.y, a.z)
        frames = imu_frames(msg.header.frame_id, self.frame, self.body)
        if frames is None:
            return gyro, acc
        matrix = self.node.tf.static(*frames)
        if matrix is None:
            self.error = f'no TF {frames[0]} <- {frames[1]}'
            return None
        return to_body(matrix[:3, :3], gyro, acc)
