"""cmd_vel in the message type the robot driver takes: Twist or TwistStamped."""

from __future__ import annotations

from geometry_msgs.msg import Twist, TwistStamped

from dharma_control.core.command import Command
from dharma_control.utils.convert import to_twist
from dharma_utils.robot import RobotProfile
from dharma_utils.ros import COMMAND

TYPES = {'twist': Twist, 'twist_stamped': TwistStamped}


class CommandPublisher:
    """The one cmd_vel publisher: Twist, or TwistStamped stamped now in the base frame."""

    def __init__(self, node, robot: RobotProfile):
        self.node, self.frame = node, robot.frames.base
        msg_type = TYPES[robot.driver.cmd_vel_type]
        self.stamped = msg_type is TwistStamped
        self.pub = node.create_publisher(msg_type, 'cmd_vel', COMMAND)
        self.topic_name = self.pub.topic_name  # remapped, on Foxy too

    def publish(self, cmd: Command):
        """Publish one command in the configured type."""
        twist = to_twist(cmd)
        if not self.stamped:
            self.pub.publish(twist)
            return
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.twist = twist
        self.pub.publish(msg)
