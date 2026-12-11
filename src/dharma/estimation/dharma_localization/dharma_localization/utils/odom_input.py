"""How odometry reaches the node (robot.odometry.mode): the leveled bridge, TF or a topic."""

from __future__ import annotations

import math

from nav_msgs.msg import Odometry
import numpy as np
from sensor_msgs.msg import Imu
from tf2_ros import TransformException

from dharma_localization.core.bridge import Bridge, make_bridge
from dharma_localization.core.leveling import Leveler, StillLimits
from dharma_localization.core.tags import describe
from dharma_localization.utils.conversions import StaticTransforms, imu_vectors
from dharma_utils.config import ConfigError
from dharma_utils.math import make_transform
from dharma_utils.robot import ODOMETRY_MODES
from dharma_utils.ros import SENSOR, compat
from dharma_utils.ros.tf import CACHE_SEC, lookup_in

BRIDGE_FRAMES = ('lio_odom_frame', 'lio_body_frame', 'imu_frame')  # mode bridge needs all three
STALE_PERIODS = 5  # mode topic: odometry older than this many robot.odometry.rate_hz periods
STALE_SEC = 1.0  # mode topic: the age limit when robot.odometry.rate_hz is 0
QUAT_NORM_TOL = 0.1  # mode topic: a quaternion whose norm is further from 1 is refused


class BridgeInput:
    """Mode bridge: two static transforms over the estimator's own TF edge, leveled by the IMU."""

    def __init__(self, node, group):
        self.node = node
        cfg = node.config.value
        self.missing = tuple(name for name in BRIDGE_FRAMES if not getattr(cfg, name))
        lv = cfg.leveling
        if lv.enabled and not lv.imu_topic:
            node.log.warning('leveling off: leveling.imu_topic is empty')
        leveling = lv.enabled and bool(lv.imu_topic)
        limits = StillLimits(lv.window_sec, math.radians(lv.max_rate_deg_s),
                             lv.max_accel_spread, math.radians(lv.max_tilt_deg))  # fmt: skip
        self.leveler = Leveler(limits, lv.timeout_sec, leveling)
        self.bridge: Bridge | None = None
        self.relevel = True  # (re)compute the bridge: at start and after an odometry restart
        self.static = StaticTransforms(node)
        self.imu_rotations: dict[str, np.ndarray] = {}  # header frame -> into imu_frame axes
        self.no_tf = ''  # header frame of the last IMU sample ignored for lack of TF
        # The IMU is read only while leveling: a 200 Hz subscription kept after the bridge is up
        # woke the node's four threads 200 times a second for samples it dropped (S10).
        self.group, self.imu_topic = group, lv.imu_topic if leveling else ''
        self.imu = None
        self._read_imu()

    def _read_imu(self):
        """Subscribe to the leveling IMU (no topic, or already subscribed: nothing)."""
        if self.imu_topic and self.imu is None:
            self.imu = self.node.create_subscription(
                Imu, self.imu_topic, self.on_imu, SENSOR, callback_group=self.group
            )

    def _release_imu(self):
        """Stop reading the IMU once leveled (restart subscribes again)."""
        imu, self.imu = self.imu, None
        if imu is not None:
            self.node.destroy_subscription(imu)

    @property
    def ready(self) -> bool:
        """Return True once the bridge is up."""
        return self.bridge is not None

    def odom_base(self, stamp=None) -> np.ndarray | None:
        """Return the 4x4 odom->base through the bridge (latest, or at stamp), or None."""
        cfg = self.node.config.value
        lio = self.node.tf.lookup(cfg.lio_odom_frame, cfg.lio_body_frame, stamp)
        return None if lio is None or self.bridge is None else self.bridge.odom_base(lio.matrix)

    def problem(self) -> str:
        """Return the empty bridge frames, or '': the estimator reports its own state."""
        if self.missing:
            return f'{", ".join(self.missing)} empty: mode bridge cannot start'
        return ''

    def poll(self) -> bool:
        """Bring the bridge up when due; return True only the first time it comes up."""
        if self.missing:
            self.node.log.error('mode bridge cannot start: estimator frames empty',
                                missing=self.missing, throttle=10.0)  # fmt: skip
            return False
        first = self.bridge is None
        return self.relevel and self.try_bridge() and first

    def try_bridge(self) -> bool:
        """Publish the static bridge once the URDF and the IMU allow it (leveled odom)."""
        node, cfg = self.node, self.node.config.value
        base_imu = node.tf.static(node.base, cfg.imu_frame)
        lio = node.tf.lookup(cfg.lio_odom_frame, cfg.lio_body_frame)
        if base_imu is None or lio is None:
            node.log.info(
                'waiting for the URDF and the odometry', error=node.tf.error, throttle=10.0
            )
            return False
        level, decided, reason = self.leveler.level(base_imu, lio.matrix, node.now_sec())
        if reason and self.no_tf:
            reason = f'{reason}; IMU frame {self.no_tf!r} has no TF to {cfg.imu_frame!r}'
        if not decided:
            node.log.info('waiting to level odom', reason=reason, throttle=5.0)
            return False
        if reason and self.leveler.enabled:
            node.log.warning('odom not gravity-aligned', reason=reason)
        self.bridge, self.relevel = make_bridge(base_imu, level), False
        self._release_imu()
        self.static.send([(self.bridge.odom_init, node.odom, cfg.lio_odom_frame),
                          (self.bridge.body_base, cfg.lio_body_frame, node.base)])  # fmt: skip
        node.log.event(
            'bridge_up', leveled=self.bridge.leveled, tilt=describe(self.bridge.odom_init)
        )
        return True

    def restart(self):
        """Level again for the new start; the old bridge stays up meanwhile."""
        self.leveler.restart()
        self.relevel = True
        self._read_imu()

    def on_imu(self, msg: Imu):
        """Collect IMU samples in imu_frame axes for leveling (only until the bridge is up)."""
        if not self.relevel:
            return
        frame = msg.header.frame_id
        rotation = self.imu_rotation(frame)
        self.no_tf = '' if rotation is not None else frame
        if rotation is None:
            imu_frame = self.node.config.value.imu_frame
            self.node.log.warning(
                'IMU sample ignored: no TF to its frame', frame=frame, to=imu_frame, throttle=10.0
            )
            return
        self.leveler.add(*imu_vectors(msg, rotation))

    def imu_rotation(self, frame: str) -> np.ndarray | None:
        """Return the static rotation from an IMU header frame into imu_frame, or None."""
        imu_frame = self.node.config.value.imu_frame
        if not frame or frame == imu_frame:
            return np.eye(3)
        if frame not in self.imu_rotations:
            found = self.node.tf.static(imu_frame, frame)
            if found is None:
                return None
            self.imu_rotations[frame] = found[:3, :3]
        return self.imu_rotations[frame]


class TfInput:
    """Mode tf: odom->base is already on TF (the robot's own odometry); nothing to publish."""

    ready = True
    mode = 'tf'
    waiting = 'waiting for odom->base on TF'

    def __init__(self, node):
        self.node = node
        self.seen = False

    def odom_base(self, stamp=None) -> np.ndarray | None:
        """Return the 4x4 odom->base from TF (latest, or at stamp), or None."""
        found = self.node.tf.lookup(self.node.odom, self.node.base, stamp)
        return None if found is None else found.matrix

    @property
    def error(self) -> str:
        """Return why the last odom->base lookup failed."""
        return self.node.tf.error

    def problem(self) -> str:
        """Return '': TF holds the robot's own odom->base, whose age TF lookups judge."""
        return ''

    def poll(self) -> bool:
        """Return True only the first time odom->base is on TF."""
        if self.seen:
            return False
        if self.odom_base() is None:
            self.node.log.info(self.waiting, error=self.error, throttle=10.0)
            return False
        self.seen = True
        self.node.log.event('odometry_up', mode=self.mode)
        return True

    def restart(self):
        """Nothing to redo: the driver's odom->base carries on."""


class TopicInput(TfInput):
    """Mode topic: broadcast odom->base from a nav_msgs/Odometry topic and keep it for lookups."""

    mode = 'topic'

    def __init__(self, node, group):
        super().__init__(node)
        odometry = node.robot.odometry
        self.topic = odometry.topic or node.robot.driver.topic('odom')
        if not self.topic:
            raise ConfigError(['robot.odometry.topic: empty, and robot.driver.odom_topic too'])
        self.waiting = f'waiting for nav_msgs/Odometry on {self.topic}'
        self.max_age = STALE_PERIODS / odometry.rate_hz if odometry.rate_hz > 0.0 else STALE_SEC
        self.last: float | None = None  # node clock of the last message broadcast
        self.pose: np.ndarray | None = None  # its odom->base (4x4), as it came, without TF
        # what the node broadcasts, looked up here: no /tf listener reads its own odom->base back
        self.buffer = compat.tf_buffer(CACHE_SEC)
        self.lookup_error = ''
        node.create_subscription(Odometry, self.topic, self.on_odometry, SENSOR,
                                 callback_group=group)  # fmt: skip

    def odom_base(self, stamp=None) -> np.ndarray | None:
        """Return odom->base like mode tf; the latest is None once the topic is stale."""
        if stamp is None:
            if self.last is None:
                return None
            problem = self.problem()
            if problem:
                self.node.log.error(f'{problem}: no tracking until it resumes', throttle=5.0)
                return None
        now = self.node.get_clock().now().nanoseconds * 1e-9
        try:  # tf2's interpolation and errors, as a TF lookup of the broadcast had them
            return lookup_in(self.buffer, self.node.odom, self.node.base, stamp, now).matrix
        except TransformException as error:
            self.lookup_error = str(error)
            return None

    @property
    def error(self) -> str:
        """Return why the last odom->base lookup failed."""
        return self.lookup_error

    def problem(self) -> str:
        """Return why the odometry is stale (no valid message for max_age), or ''."""
        last = self.last
        age = 0.0 if last is None else self.node.now_sec() - last
        if age <= self.max_age:
            return ''
        return f'odometry stale: nothing valid on {self.topic} for {age:.1f} s'

    def on_odometry(self, msg: Odometry):
        """Broadcast a valid pose as odom->base at its stamp (now when it has none)."""
        node, header = self.node, msg.header
        frames = (header.frame_id or node.odom, msg.child_frame_id or node.base)
        if frames != (node.odom, node.base):
            node.log.warning('odometry frames differ from the robot frames, taken as them',
                             topic=self.topic, frames=frames, robot=(node.odom, node.base),
                             throttle=30.0)  # fmt: skip
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        position, quaternion = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        problem = pose_problem(position, quaternion)
        if problem:
            node.log.warning('odometry message dropped', topic=self.topic, reason=problem,
                             throttle=5.0)  # fmt: skip
            return
        matrix = make_transform(position, quaternion)
        stamp = header.stamp if header.stamp.sec or header.stamp.nanosec else None
        self.buffer.set_transform(
            node.tf_out.send(matrix, node.odom, node.base, stamp), 'odometry'
        )
        self.last, self.pose = node.now_sec(), matrix


def pose_problem(position, quaternion) -> str:
    """Return why a pose cannot be broadcast (non-finite, not a unit quaternion), or ''."""
    if not all(math.isfinite(v) for v in position):
        return f'position not finite: {position}'
    if not all(math.isfinite(v) for v in quaternion):
        return f'orientation not finite: {quaternion}'
    norm = math.sqrt(sum(v * v for v in quaternion))
    if abs(norm - 1.0) > QUAT_NORM_TOL:
        return f'orientation is not a unit quaternion (norm {norm:.3f})'
    return ''


def odom_input(node, group) -> BridgeInput | TfInput:
    """Return the odometry input of robot.odometry.mode; raise ConfigError for another mode."""
    mode = node.robot.odometry.mode
    if mode == 'tf':
        return TfInput(node)
    if mode == 'topic':
        return TopicInput(node, group)
    if mode != 'bridge':
        supported = f'use {ODOMETRY_MODES}'
        raise ConfigError([f'robot.odometry.mode: {mode!r} is not supported, {supported}'])
    return BridgeInput(node, group)
