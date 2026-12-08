"""Mode topic looks up its own odom->base in a private buffer, as TF had it read back."""

from __future__ import annotations

from types import SimpleNamespace

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.time import Time
from tf2_ros import TransformException

from dharma_localization.utils.odom_input import TopicInput
from dharma_utils.math import Pose2D
from dharma_utils.ros import compat
from dharma_utils.ros.convert import matrix_to_pose, transform_stamped, transform_to_matrix
from dharma_utils.ros.tf import CACHE_SEC
from dharma_utils.ros.time import to_stamp

RATE_HZ = 20.0
T0 = 1000.0


class TopicNode:
    """A node for TopicInput whose broadcast also reaches heard, the /tf listener of before."""

    odom, base = 'odom', 'base_link'

    def __init__(self, heard):
        self.heard, self.now = heard, 0.0
        self.robot = SimpleNamespace(odometry=SimpleNamespace(topic='/odom', rate_hz=RATE_HZ))
        quiet = lambda *_args, **_kwargs: None  # noqa: E731
        self.log = SimpleNamespace(warning=quiet, error=quiet)
        self.tf_out = self
        self.subscribed = []

    def create_subscription(self, msg_type, topic, *_args, **_kwargs):
        self.subscribed.append(topic)

    def now_sec(self) -> float:
        return self.now

    def get_clock(self):
        return SimpleNamespace(now=lambda: Time(nanoseconds=round(self.now * 1e9)))

    def send(self, matrix, parent, child, stamp=None):
        t = transform_stamped(matrix, parent, child, stamp)
        self.heard.set_transform(t, 'default_authority')
        return t


def odometry(at: float) -> Odometry:
    """Return the recorded odometry at time at: an arc driven from T0."""
    t = at - T0
    msg = Odometry()
    msg.header.stamp = to_stamp(at)
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
    msg.pose.pose = matrix_to_pose(Pose2D(0.4 * t, 0.1 * t * t, 0.3 * t).to_matrix())
    return msg


def old_path(heard, stamp):
    """Return odom->base as the node read its broadcast back through /tf, or None."""
    try:
        t = heard.lookup_transform('odom', 'base_link', Time() if stamp is None else stamp)
    except TransformException:
        return None
    return transform_to_matrix(t.transform)


def test_topic_input_odom_base_is_what_tf_gave_back():
    heard = compat.tf_buffer(CACHE_SEC)
    node = TopicNode(heard)
    topic = TopicInput(node, group=None)
    assert node.subscribed == ['/odom']
    stamps = [T0 + i / RATE_HZ for i in range(40)]
    for at in stamps:
        node.now = at + 0.01
        topic.on_odometry(odometry(at))
    exact = [Time.from_msg(to_stamp(at)) for at in stamps]
    between = [Time.from_msg(to_stamp(at + 0.3 / RATE_HZ)) for at in stamps[:-1]]
    outside = [Time.from_msg(to_stamp(stamps[0] - 0.5)), Time.from_msg(to_stamp(stamps[-1] + 0.5))]
    for stamp in [None, *exact, *between, *outside]:
        expected, found = old_path(heard, stamp), topic.odom_base(stamp)
        assert (found is None) == (expected is None), stamp
        if expected is not None:
            assert np.array_equal(found, expected), stamp
    assert all(topic.odom_base(stamp) is None for stamp in outside)  # too old, in the future
    assert 'extrapolation' in topic.error.lower()
    node.now = stamps[-1] + 1.0  # the topic went silent: the latest is stale, the past is kept
    assert topic.odom_base() is None
    assert np.array_equal(topic.odom_base(exact[-1]), old_path(heard, exact[-1]))
