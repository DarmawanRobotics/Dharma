"""Watch the LiDAR-inertial odometry and report when it can no longer be trusted."""

from __future__ import annotations

import math
import time

from nav_msgs.msg import Odometry
import numpy as np
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty

from dharma_interfaces.msg import OdometryStatus
from dharma_odometry.core.config import MonitorConfig
from dharma_odometry.core.monitor import EventKind, OdometryMonitor, OdometryState
from dharma_odometry.core.restart import PoseSample
from dharma_utils.ros import EVENTS, SENSOR, DharmaNode, run
from dharma_utils.ros.time import to_sec


def robot_speed_limit(robot) -> float:
    """Return the fastest planar speed of the robot (m/s)."""
    return math.hypot(robot.limits.max_vx, robot.limits.max_vy)


class OdometryMonitorNode(DharmaNode):
    """odometry/status (OdometryStatus, latched) and odometry/restarted from /Odometry."""

    def __init__(self, **kwargs):
        super().__init__('odometry_monitor_node', **kwargs)
        self.config = self.declare_config(MonitorConfig)
        self.robot = self.declare_robot()
        self.monitor = OdometryMonitor(self.config.value, robot_speed_limit(self.robot.value))
        self.config.on_change(lambda _old, _new: self.reconfigure())
        self.robot.on_change(lambda _old, _new: self.reconfigure())
        self.last_state: OdometryState | None = None

        c = self.config
        self.status_pub = self.latched(OdometryStatus, 'odometry/status')
        self.restart_pub = self.create_publisher(Empty, 'odometry/restarted', EVENTS)
        self.create_subscription(Odometry, c.odom_topic, self.on_odometry, 20)
        if c.leg_odom_topic:
            self.create_subscription(Odometry, c.leg_odom_topic, self.on_leg_odometry, 20)
        if c.imu_topic:
            self.create_subscription(Imu, c.imu_topic, self.on_imu, SENSOR)
        self.every(c.status_period_sec, self.publish_status, steady=True)
        self.publish_status()
        self.log.info(
            'watching odometry',
            odom=c.odom_topic,
            leg=c.leg_odom_topic or 'off',
            imu=c.imu_topic or 'off',
        )

    def reconfigure(self):
        """Apply changed parameters to the monitor."""
        self.monitor.configure(self.config.value, robot_speed_limit(self.robot.value))

    def on_imu(self, msg: Imu):
        """Feed the stillness window (IMU axes = odometry body axes)."""
        w, a = msg.angular_velocity, msg.linear_acceleration
        self.monitor.on_imu(time.monotonic(), (w.x, w.y, w.z), (a.x, a.y, a.z))

    def on_leg_odometry(self, msg: Odometry):
        """Feed the robot's own planar speed (twist in the base frame)."""
        v = msg.twist.twist.linear
        self.monitor.on_leg(time.monotonic(), v.x, v.y)

    def on_odometry(self, msg: Odometry):
        """Check every estimator pose for jumps and restarts."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = PoseSample(
            to_sec(msg.header.stamp), np.array([p.x, p.y, p.z]), (q.x, q.y, q.z, q.w)
        )
        if not (np.all(np.isfinite(pose.position)) and all(map(math.isfinite, pose.orientation))):
            self.log.warning('non-finite odometry pose ignored', throttle=5.0)
            return
        event = self.monitor.on_odometry(time.monotonic(), pose)
        if event is None:
            return
        if event.kind is EventKind.RESTART:
            self.log.error('odometry restarted: odom frame reset', reason=event.message)
            self.restart_pub.publish(Empty())
        else:
            self.log.error('odometry jumped', reason=event.message)
        self.publish_status()

    def publish_status(self):
        """Publish the current state (latched) and log transitions."""
        status = self.monitor.status(time.monotonic())
        msg = OdometryStatus(
            state=status.state.value,
            speed=float(status.speed),
            tilt=float(status.tilt),
            message=status.message,
        )
        msg.header.stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(msg)
        if status.state is self.last_state:
            return
        if self.last_state is not None:
            if status.state is OdometryState.OK:
                self.log.info('odometry ok')
            else:
                self.log.warning(f'odometry {status.state.name.lower()}', reason=status.message)
        self.last_state = status.state


def main(args=None):
    """Run the odometry monitor."""
    run(OdometryMonitorNode, args=args)


if __name__ == '__main__':
    main()
