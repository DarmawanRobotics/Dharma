"""docking_node in-process: a kinematic robot, a tag on TF, sit / charge hooks, a battery."""

from __future__ import annotations

import math

from geometry_msgs.msg import TransformStamped, Twist
import rclpy
from rclpy.parameter import Parameter
from ros_rig import call, spin
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from dharma_interfaces.msg import ControlStatus, DockingStatus
from dharma_navigation.docking_node import DockingNode
from dharma_utils.math import Pose2D, quat_from_rpy
from dharma_utils.ros import LATCHED
from dharma_utils.testing import Collector, wait_for

S = DockingStatus
TAG = Pose2D(2.5, 0.2, math.pi)  # the tag in odom, its normal toward -x


class DockWorld:
    """Drives a pose with control/dock_cmd_vel; publishes odom -> base_link and the tag."""

    def __init__(self, name: str):
        self.node = rclpy.create_node(name)
        self.pose, self.cmd, self.charging, self.calls = Pose2D(1.0, 0.0, 0.1), Twist(), False, []
        self.tf = TransformBroadcaster(self.node)
        self.battery = self.node.create_publisher(BatteryState, 'battery', 10)
        self.node.create_subscription(Twist, 'control/dock_cmd_vel', self.on_cmd, 10)
        for name_ in ('sit', 'charge', 'charge_stop', 'stand'):
            self.node.create_service(Trigger, f'/robot/{name_}', self.hook(name_))
        self.node.create_service(Trigger, 'navigation/stop', self.hook('navigation_stop'))
        self.node.create_timer(0.05, self.tick)

    def hook(self, name):
        def answer(request, response):
            self.calls.append(name)
            self.charging = {'charge': True, 'charge_stop': False}.get(name, self.charging)
            response.success, response.message = True, f'{name} ok'
            return response

        return answer

    def on_cmd(self, msg: Twist):
        self.cmd = msg

    def transform(self, parent, child, x, y, z, roll, yaw, stamp):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.translation.z = float(z)
        q = quat_from_rpy(roll, 0.0, yaw)
        r = t.transform.rotation
        r.x, r.y, r.z, r.w = (float(v) for v in q)
        return t

    def tick(self):
        c, dt = self.cmd, 0.05
        self.pose = self.pose @ Pose2D(c.linear.x * dt, c.linear.y * dt, c.angular.z * dt)
        stamp = self.node.get_clock().now().to_msg()
        p = self.pose
        frames = [self.transform('odom', 'base_link', p.x, p.y, 0.0, 0.0, p.yaw, stamp)]
        local = p.between(TAG)
        if math.hypot(local.x, local.y) > 0.4:  # a camera sees it until very close
            # tag frame: z along the normal toward the viewer, as the simulator's plates
            yaw = local.yaw - math.pi / 2.0
            tag = ('base_link', 'charging_dock', local.x, local.y, 0.4, -math.pi / 2.0, yaw)
            frames.append(self.transform(*tag, stamp))
        self.tf.sendTransform(frames)
        status = BatteryState.POWER_SUPPLY_STATUS_CHARGING if self.charging else 2
        self.battery.publish(BatteryState(percentage=0.5, power_supply_status=status))


def start_rig(name):
    params = [
        Parameter('hooks.sit', value=['/robot/sit']),
        Parameter('hooks.charge', value=['/robot/charge']),
        Parameter('hooks.stop_charge', value=['/robot/charge_stop']),
        Parameter('hooks.stand', value=['/robot/stand']),
        Parameter('hooks.sit_settle_sec', value=0.2),
        Parameter('hooks.stand_settle_sec', value=0.2),
        Parameter('settle.time_sec', value=0.3),
        Parameter('charge.confirm_timeout_sec', value=30.0),  # off by default
    ]
    docking = DockingNode(parameter_overrides=params)
    world = DockWorld(name)
    status = Collector(world.node, DockingStatus, 'docking/status', LATCHED)
    return docking, world, status, spin(docking, world.node)


def test_dock_sit_charge_and_undock(ros):
    """K1: dock onto the tag, call the hooks in order, confirm charging, undock again."""
    docking, world, status, spinner = start_rig('dock_world_a')
    try:
        node = world.node
        assert wait_for(lambda: docking.pose_input() is not None, 5.0)
        assert call(spinner, node, Trigger, 'docking/dock').success
        assert wait_for(lambda: status.last is not None and status.last.state == S.DOCKED, 60.0), (
            status.last
        )
        assert status.last.charging and status.last.attempt == 1
        assert world.calls == ['navigation_stop', 'sit', 'charge']
        goal_x = TAG.x - docking.config.goal.distance
        assert abs(world.pose.x - goal_x) < 0.05 and abs(world.pose.y - TAG.y) < 0.04
        assert not call(spinner, node, Trigger, 'docking/dock').success  # undock first
        assert call(spinner, node, Trigger, 'docking/undock').success
        assert wait_for(lambda: status.last.state == S.IDLE, 30.0), status.last
        assert world.calls[-2:] == ['charge_stop', 'stand']
        assert world.pose.x < goal_x - docking.config.undock.distance + 0.05
    finally:
        spinner.stop()
        docking.destroy_node()
        world.node.destroy_node()


def test_estop_fails_docking_and_zero_is_published(ros):
    docking, world, status, spinner = start_rig('dock_world_b')
    try:
        node = world.node
        cmds = Collector(node, Twist, 'control/dock_cmd_vel')
        control = node.create_publisher(ControlStatus, 'control/status', LATCHED)
        assert wait_for(lambda: docking.pose_input() is not None, 5.0)
        assert call(spinner, node, Trigger, 'docking/dock').success
        assert wait_for(lambda: status.last is not None and status.last.state == S.APPROACHING,
                        30.0)  # fmt: skip
        control.publish(ControlStatus(estop=True, armed=False))
        assert wait_for(lambda: status.last.state == S.FAILED, 3.0)
        assert 'e-stop' in status.last.message
        last = cmds.last
        assert last.linear.x == last.linear.y == last.angular.z == 0.0
        assert call(spinner, node, Trigger, 'docking/cancel').success
        assert wait_for(lambda: status.last.state == S.IDLE, 2.0)
    finally:
        spinner.stop()
        docking.destroy_node()
        world.node.destroy_node()
