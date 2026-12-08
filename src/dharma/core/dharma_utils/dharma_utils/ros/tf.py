"""TF lookups as numpy transforms, with the age of the data and per-edge diagnostics."""

from __future__ import annotations

from dataclasses import dataclass

from geometry_msgs.msg import TransformStamped
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster, TransformException
import yaml

from dharma_utils.math import Pose2D
from dharma_utils.ros import compat
from dharma_utils.ros.convert import transform_stamped, transform_to_matrix
from dharma_utils.ros.time import to_sec

# libyaml when present: edge_ages parses the whole TF buffer on every call, and the pure-Python
# SafeLoader costs most of a core on an ARM robot computer at 10 Hz
SAFE_LOADER = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)

FUTURE_TOLERANCE = 0.5
"""Seconds a transform may be stamped ahead of the node's clock and still be fresh."""
CACHE_SEC = 10.0
"""Seconds of transforms a TF buffer keeps (TfCache, and a node's private buffer)."""


@dataclass(frozen=True)
class TfResult:
    """A looked-up transform, the time it is valid at and how old that is."""

    matrix: np.ndarray
    stamp: float
    age: float

    @property
    def pose2d(self) -> Pose2D:
        """Planar part of the transform."""
        return Pose2D.from_matrix(self.matrix)


GLOBAL_TF = '/tf'
GLOBAL_TF_STATIC = '/tf_static'
AUTHORITY = 'default_authority'
TF_DEPTH = 10
"""/tf messages kept for a listener that falls behind: the newest win, older ones are skipped."""
TF_STATIC_DEPTH = 100
"""/tf_static messages kept (reliable, transient local): every publisher's latched transforms."""


def lookup_in(buffer, target: str, source: str, stamp, now: float) -> TfResult:
    """Return target <- source of a tf2 buffer at stamp (None: latest), aged at now (seconds)."""
    # raises tf2_ros.TransformException; TfCache.lookup and a node's private buffer share it
    when = (
        Time() if stamp is None else (stamp if isinstance(stamp, Time) else Time.from_msg(stamp))
    )
    t = buffer.lookup_transform(target, source, when)
    at = to_sec(t.header.stamp)
    return TfResult(transform_to_matrix(t.transform), at, now - at)


class GlobalTfListener:
    """Feed a tf2 buffer from /tf and /tf_static, also for a node in a namespace."""

    def __init__(self, buffer, node, depth: int = TF_DEPTH, dynamic: bool = True):
        self.buffer = buffer
        self.node = node
        # One group of its own, so a long node callback never delays TF; no QoS event handlers,
        # which busy-wake a MultiThreadedExecutor on Jazzy (README, TF).
        self.group = MutuallyExclusiveCallbackGroup()
        events = compat.no_event_handlers()
        latched = QoSProfile(
            depth=TF_STATIC_DEPTH,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        # A Python listener pays about 1 ms per /tf message: a node that only needs the URDF
        # (dynamic False) does not subscribe /tf at all.
        self.tf_sub = None
        if dynamic:
            newest = QoSProfile(
                depth=depth, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST
            )
            self.tf_sub = node.create_subscription(
                TFMessage,
                GLOBAL_TF,
                self.callback,
                newest,
                callback_group=self.group,
                event_callbacks=events,
            )
        self.tf_static_sub = node.create_subscription(
            TFMessage,
            GLOBAL_TF_STATIC,
            self.static_callback,
            latched,
            callback_group=self.group,
            event_callbacks=events,
        )

    def callback(self, msg: TFMessage):
        """Add dynamic transforms to the buffer."""
        for transform in msg.transforms:
            self.buffer.set_transform(transform, AUTHORITY)

    def static_callback(self, msg: TFMessage):
        """Add static transforms to the buffer."""
        for transform in msg.transforms:
            self.buffer.set_transform_static(transform, AUTHORITY)

    def unregister(self):
        """Destroy the subscriptions."""
        if self.tf_sub is not None:
            self.node.destroy_subscription(self.tf_sub)
        self.node.destroy_subscription(self.tf_static_sub)


class TfCache:
    """TF buffer and listener on a node; static transforms are cached once found."""

    def __init__(self, node, cache_sec: float = CACHE_SEC, dynamic: bool = True):
        self.node = node
        self.buffer = compat.tf_buffer(cache_sec)
        self.listener = GlobalTfListener(self.buffer, node, dynamic=dynamic)
        self._static: dict[tuple[str, str], np.ndarray] = {}
        self.error = ''

    def lookup(self, target: str, source: str, stamp=None) -> TfResult | None:
        """Return target <- source at stamp (None: the latest common time), or None."""
        now = self.node.get_clock().now().nanoseconds * 1e-9
        try:
            return lookup_in(self.buffer, target, source, stamp, now)
        except TransformException as error:
            self.error = str(error)
            return None

    def fresh(self, target: str, source: str, max_age: float) -> TfResult | None:
        """Return the latest transform when it is at most max_age old and not in the future."""
        result = self.lookup(target, source)
        if result is not None and result.age > max_age:
            self.error = f'{target} <- {source} is {result.age:.2f} s old'
            return None
        # a clock ahead of the node, or sim time before /clock (now = 0), is no fresh transform
        if result is not None and result.age < -FUTURE_TOLERANCE:
            self.error = f'{target} <- {source} is stamped {-result.age:.2f} s in the future'
            return None
        return result

    def static(self, target: str, source: str) -> np.ndarray | None:
        """Return a transform that never changes (URDF, extrinsics), cached."""
        key = (target, source)
        if key not in self._static:
            result = self.lookup(target, source)
            if result is None:
                return None
            self._static[key] = result.matrix
        return self._static[key]

    def edge_ages(self) -> dict[str, tuple[str, float]]:
        """Return child -> (parent, age of its newest transform) for every dynamic edge."""
        try:
            frames = yaml.load(self.buffer.all_frames_as_yaml(), Loader=SAFE_LOADER) or {}
        except yaml.YAMLError:
            return {}
        now = self.node.get_clock().now().nanoseconds * 1e-9
        out = {}
        for child, info in frames.items():
            newest = float(info.get('most_recent_transform', 0.0) or 0.0)
            if newest > 0.0:
                out[child] = (info.get('parent', ''), now - newest)
        return out


class TfPublisher:
    """Broadcast dynamic and static transforms from numpy matrices."""

    def __init__(self, node):
        self.node = node
        self._dynamic = TransformBroadcaster(node)
        self._static = StaticTransformBroadcaster(node)

    def send(self, matrix: np.ndarray, parent: str, child: str, stamp=None) -> TransformStamped:
        """Broadcast a dynamic transform (stamp: now by default); return the message sent."""
        stamp = stamp or self.node.get_clock().now().to_msg()
        t = transform_stamped(matrix, parent, child, stamp)
        self._dynamic.sendTransform(t)
        return t

    def send_static(self, transforms: list[tuple[np.ndarray, str, str]]):
        """Latch static transforms (all of them in one message)."""
        stamp = self.node.get_clock().now().to_msg()
        self._static.sendTransform([transform_stamped(m, p, c, stamp) for m, p, c in transforms])
