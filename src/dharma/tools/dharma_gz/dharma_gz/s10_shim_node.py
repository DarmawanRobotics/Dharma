"""The S10's driver (s10_driver) in Gazebo: /s10 topics of the robot from the simulated body."""

from __future__ import annotations

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32, String

from dharma_gz.core.drive import Drive, DriveLimits

RATE_HZ = 50.0


class S10ShimNode(Node):
    """cmd_vel -> the body (delay, clamps, acceleration); odom, height, battery, charge_state."""

    def __init__(self):
        super().__init__('s10_driver', namespace='s10')
        p = self.declare_parameter
        lim = DriveLimits(
            accel=p('accel', 1.0).value, decel=p('decel', 1.5).value,
            yaw_accel=p('yaw_accel', 1.6).value, delay=p('delay', 0.15).value,
        )  # fmt: skip
        self.height = p('height', 0.385).value
        self.drive = Drive(lim)
        self.body = self.create_publisher(Twist, p('body_cmd_topic', '/gz/s10/cmd_vel').value, 10)
        # reliable, as s10_driver: a best-effort or a reliable reader takes them
        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.height_pub = self.create_publisher(Float32, 'height', 10)
        self.battery_pub = self.create_publisher(BatteryState, 'battery', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)  # fmt: skip
        self.charge_pub = self.create_publisher(String, 'charge_state', latched)
        self.charge_pub.publish(String(data='idle'))  # kept: a latched sample for late readers
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, p('gz_odom_topic', '/gz/s10/odometry').value,
                                 self.on_odom, qos_profile_sensor_data)  # fmt: skip
        self.last = None
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.create_timer(0.1, self.slow)
        self.create_timer(1.0, self.battery)

    def now(self) -> float:
        """Return the node clock (sim time) in s."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg: Twist):
        """Take a command (the driver clamps it; the body follows after the delay)."""
        self.drive.command(self.now(), msg.linear.x, msg.linear.y, msg.angular.z)

    def tick(self):
        """Move the body toward the delayed command within the acceleration limits."""
        now = self.now()
        dt = 1.0 / RATE_HZ if self.last is None else max(0.0, min(0.1, now - self.last))
        self.last = now
        vx, vy, wz = self.drive.step(now, dt)
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = vx, vy, wz
        self.body.publish(out)

    def on_odom(self, msg: Odometry):
        """Republish the body's odometry as the driver's (frames odom -> base_link)."""
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        self.odom_pub.publish(msg)

    def slow(self):
        """Publish the body height (MotionStatus Height on the robot), 10 Hz."""
        self.height_pub.publish(Float32(data=float(self.height)))

    def battery(self):
        """Publish a full battery, discharging (1 Hz)."""
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage, msg.percentage, msg.present = 52.0, 0.9, True
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.battery_pub.publish(msg)


def main(args=None):
    """Run the shim."""
    rclpy.init(args=args)
    node = S10ShimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
