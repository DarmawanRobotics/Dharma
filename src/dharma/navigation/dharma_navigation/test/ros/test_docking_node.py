"""docking_node in-process: a kinematic robot, a tag on TF, engage / charge hooks, a battery."""

from __future__ import annotations

import math
import time

from geometry_msgs.msg import TransformStamped, Twist
import pytest
import rclpy
from rclpy.parameter import Parameter
from ros_rig import call, listen, measured_robot, spin
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from dharma_interfaces.msg import ControlStatus, DockingStatus, SiteTag, SiteTags
from dharma_navigation.core.docking.state import DockState
from dharma_navigation.docking_node import DockingNode
from dharma_utils.config import ConfigError
from dharma_utils.math import Pose2D, quat_from_rpy
from dharma_utils.ros import LATCHED
from dharma_utils.testing import Collector, wait_for

S = DockingStatus
TAG = Pose2D(2.5, 0.2, math.pi)  # the tag in odom, its normal toward -x
DOCK_TAG = 'dock_7'  # declared with the role dock in the site's tags (site/tags)


def site_tags(site: str, *tags: tuple[str, str]) -> SiteTags:
    """Return a site/tags message: (frame, role) per declared tag."""
    return SiteTags(site=site, tags=[SiteTag(frame=f, role=r) for f, r in tags])


class DockWorld:
    """Drives a pose with control/dock_cmd_vel; publishes odom -> base_link and the tag."""

    def __init__(self, name: str):
        self.node = rclpy.create_node(name)
        self.pose, self.cmd, self.charging, self.calls = Pose2D(1.0, 0.0, 0.1), Twist(), False, []
        self.tf = TransformBroadcaster(self.node)
        self.battery = self.node.create_publisher(BatteryState, 'battery', 10)
        listen(self.node, Twist, 'control/dock_cmd_vel', self.on_cmd)
        for name_ in ('sit', 'charge', 'charge_stop', 'stand'):
            self.node.create_service(Trigger, f'/robot/{name_}', self.hook(name_))
        self.node.create_service(Trigger, 'navigation/stop', self.hook('navigation_stop'))
        self.tags = self.node.create_publisher(SiteTags, 'site/tags', LATCHED)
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
            tag = ('base_link', DOCK_TAG, local.x, local.y, 0.4, -math.pi / 2.0, yaw)
            frames.append(self.transform(*tag, stamp))
        self.tf.sendTransform(frames)
        status = BatteryState.POWER_SUPPLY_STATUS_CHARGING if self.charging else 2
        self.battery.publish(BatteryState(percentage=0.5, power_supply_status=status))


def start_rig(name, tags: SiteTags | None = None):
    params = [
        Parameter('hooks.engage', value=['/robot/sit']),
        Parameter('hooks.start_charge', value=['/robot/charge']),
        Parameter('hooks.stop_charge', value=['/robot/charge_stop']),
        Parameter('hooks.release', value=['/robot/stand']),
        Parameter('hooks.engage_settle_sec', value=0.2),
        Parameter('hooks.release_settle_sec', value=0.2),
        Parameter('settle.time_sec', value=0.3),
        Parameter('charge.confirm_timeout_sec', value=30.0),  # off by default
    ]
    docking = DockingNode(parameter_overrides=measured_robot() + params)
    world = DockWorld(name)
    if tags is None:
        tags = site_tags('lobby', ('base_map', ''), (DOCK_TAG, SiteTag.ROLE_DOCK))
    if tags is not False:
        world.tags.publish(tags)
    status = Collector(world.node, DockingStatus, 'docking/status', LATCHED)
    return docking, world, status, spin(docking, world.node)


def test_dock_engage_charge_and_undock(ros):
    """K1: dock onto the tag, call the hooks in order, confirm charging, undock again."""
    docking, world, status, spinner = start_rig('dock_world_a')
    try:
        node = world.node
        assert wait_for(lambda: docking.pose_input() is not None, 5.0)
        assert call(spinner, node, Trigger, 'docking/dock').success
        world.tags.publish(site_tags('hall', ('dock_9', SiteTag.ROLE_DOCK)))  # a site switch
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


def test_dock_is_refused_until_the_site_declares_one_dock_tag(ros):
    """The dock tag comes from site/tags: none yet, no dock or two docks refuse docking/dock."""
    docking, world, _status, spinner = start_rig('dock_world_c', tags=False)
    try:
        client = world.node.create_client(Trigger, 'docking/dock')

        def dock_until(cond, timeout: float = 5.0) -> Trigger.Response:
            end = time.monotonic() + timeout
            while True:
                reply = spinner.call(client, Trigger.Request(), 10.0)
                if cond(reply) or time.monotonic() > end:
                    return reply
                time.sleep(0.05)

        reply = dock_until(lambda r: True)
        assert not reply.success and 'site/tags' in reply.message
        world.tags.publish(site_tags('lobby', ('base_map', '')))
        reply = dock_until(lambda r: 'lobby' in r.message)
        assert not reply.success and 'no tag with the role dock' in reply.message
        world.tags.publish(
            site_tags('lobby', (DOCK_TAG, SiteTag.ROLE_DOCK), ('dock_9', SiteTag.ROLE_DOCK))
        )
        reply = dock_until(lambda r: 'dock_9' in r.message)
        assert not reply.success and 'lobby' in reply.message
        world.tags.publish(site_tags('lobby', (DOCK_TAG, SiteTag.ROLE_DOCK)))
        assert dock_until(lambda r: r.success).success
    finally:
        spinner.stop()
        docking.destroy_node()
        world.node.destroy_node()


def is_zero(cmd) -> bool:
    return cmd is not None and cmd.linear.x == cmd.linear.y == cmd.angular.z == 0.0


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
        # the status and the zero go out on two topics: either may arrive first
        assert wait_for(lambda: is_zero(cmds.last), 2.0), cmds.last
        # FAILED still reports the tag (what went wrong): the status at status_hz after it
        count = len(status.messages)
        assert wait_for(lambda: len(status.messages) >= count + 2, 3.0)
        last = status.last
        assert last.state == S.FAILED and last.tag_visible and math.isfinite(last.tag_age), last
        assert call(spinner, node, Trigger, 'docking/cancel').success
        assert wait_for(lambda: status.last.state == S.IDLE, 2.0)
    finally:
        spinner.stop()
        docking.destroy_node()
        world.node.destroy_node()


def test_dock_states_are_the_message_constants():
    """The core's states carry the names and numbers of DockingStatus, both ways."""
    constants = {n: getattr(S, n) for n in dir(S) if n.isupper() and n != 'SLOT_TYPES'}
    assert {s.name: s.value for s in DockState} == constants


@pytest.mark.parametrize(
    ('old', 'new'),
    [
        ('hooks.sit', 'hooks.engage'),
        ('hooks.charge', 'hooks.start_charge'),
        ('hooks.stand', 'hooks.release'),
        ('hooks.sit_settle_sec', 'hooks.engage_settle_sec'),
        ('hooks.stand_settle_sec', 'hooks.release_settle_sec'),
    ],
)
def test_old_hook_name_stops_the_node_with_the_new_name(ros, old, new):
    """An old hook name is not ignored as a typo: the node names the new one and stops."""
    value = 1.0 if old.endswith('_sec') else ['/robot/hook']
    with pytest.raises(ConfigError, match=rf'{old}.*{new}'):
        DockingNode(parameter_overrides=[Parameter(old, value=value)])
