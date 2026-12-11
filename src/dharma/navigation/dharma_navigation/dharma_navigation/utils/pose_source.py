"""The robot pose (TF) and body twist (odom) of path_follower_node, held only while wanted."""

from __future__ import annotations

import threading

from nav_msgs.msg import Odometry

from dharma_navigation.core.controllers import Command
from dharma_navigation.core.follower.state import PoseInput
from dharma_utils.ros import SENSOR
from dharma_utils.ros.time import monotonic

TF_IDLE_SEC = 10.0
"""Seconds an idle follower keeps /tf, /tf_static and odom after it last wanted a pose."""
TWIST_MAX_AGE = 0.5
"""An older odom twist is not used: the shaper's last command stands in for it."""


class PoseSource:
    """TF lookups of the robot pose and the odom twist; both let go while nothing wants them."""

    def __init__(self, node, group, lock):
        self.node, self.group, self.lock = node, group, lock
        self.odom = None
        self.twist: tuple[Command, float] | None = None
        # odom runs in the input group, beside the tick that releases it: a twist taken in while
        # it is released must not outlive the release
        self.twist_lock = threading.Lock()
        self.wanted: float | None = None  # when a pose was last wanted; None: released
        self.want()

    def want(self):
        """Subscribe odom (TF subscribes again on the next lookup); the idle time starts over."""
        with self.lock:
            self.wanted = monotonic()
            if self.odom is None:
                self.odom = self.node.create_subscription(
                    Odometry, 'odom', self.on_odom, SENSOR, callback_group=self.group
                )

    def pose(self) -> PoseInput | None:
        """Return the robot pose from TF with its age (frames from robot.frames)."""
        self.wanted = monotonic()
        frames = self.node.robot.frames
        result = self.node.tf.lookup(frames.map, frames.base)
        return None if result is None else PoseInput(result.pose2d, result.age)

    def on_odom(self, msg: Odometry):
        """Keep the measured body twist (used to predict a slightly old pose)."""
        t = msg.twist.twist
        twist = (Command(t.linear.x, t.linear.y, t.angular.z), monotonic())
        with self.twist_lock:
            if self.odom is not None:  # not released meanwhile (release_if_idle)
                self.twist = twist

    def measured_twist(self, now: float) -> Command | None:
        """Return the odom twist when it is younger than TWIST_MAX_AGE, else None."""
        twist = self.twist
        return twist[0] if twist is not None and now - twist[1] < TWIST_MAX_AGE else None

    def release_if_idle(self, now: float, busy: bool) -> bool:
        """Drop /tf, /tf_static and odom once not busy and no pose wanted for TF_IDLE_SEC."""
        # busy: a run, or start hooks (a start reads the pose again when its hooks answered)
        with self.lock:
            if busy or self.wanted is None or now - self.wanted <= TF_IDLE_SEC:
                return False
            with self.twist_lock:
                self.wanted, self.twist = None, None
                odom, self.odom = self.odom, None
            self.node.release_tf()
            if odom is not None:
                self.node.destroy_subscription(odom)
        self.node.log.info('idle: TF listener and odom released', idle_sec=TF_IDLE_SEC)
        return True
