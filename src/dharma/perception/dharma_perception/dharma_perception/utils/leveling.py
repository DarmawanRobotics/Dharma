"""The roll/pitch of each cloud on the node: odom -> base TF and the robot's IMU (ROS side)."""

from __future__ import annotations

import threading
import time

from rclpy.node import Node
from sensor_msgs.msg import Imu

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.tilt import (
    NO_ESTIMATE,
    ImuSample,
    Level,
    Leveler,
    SourceLog,
    described_imu,
    needs_pose,
    roll_pitch_deg,
    tf_gap,
)
from dharma_utils.config import ConfigError
from dharma_utils.ros import SENSOR, compat
from dharma_utils.ros.time import to_sec, to_stamp

SOURCE_LOG_SEC = 5.0  # a source change is logged at most this often (the current one at its end)
STOP_SEC = 1.0  # the IMU thread's time to stop


class ImuListener:
    """An IMU topic on a node and executor of its own: 200 Hz never wake the scans' executor."""

    def __init__(self, node, topic: str, callback):
        self.log = node.log
        # No global arguments: a launch's __node:= would give this node the main node's name.
        self.node = Node(
            f'{node.get_name()}_imu',
            namespace=node.get_namespace(),
            context=node.context,
            use_global_arguments=False,
            enable_rosout=False,
            start_parameter_services=False,
        )
        self.node.create_subscription(
            Imu, topic, callback, SENSOR, event_callbacks=compat.no_event_handlers()
        )
        # rclpy's EventsExecutor where it has one (DHARMA_EVENTS_EXECUTOR=0: the plain one)
        self.executor = compat.make_executor(
            context=node.context, events=compat.events_wanted(True)
        )
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, name='imu', daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except compat.ExternalShutdownException:  # the process stops
            pass
        except Exception:
            if self.node.context.ok():
                self.log.exception('IMU thread stopped: no leveling with the IMU')

    def close(self):
        """Stop the thread and destroy the node."""
        compat.stop_executor(self.executor, STOP_SEC)
        self.thread.join(STOP_SEC)
        self.node.destroy_node()


class TiltSource:
    """odom -> base near the cloud stamp and the profile's IMU at it, filter.level_source first."""

    def __init__(self, node, config: PerceptionConfig):
        self.node = node
        self.config = config
        self.topic, self.frame, self.why_off = self._imu(node, config)
        self.pose_for = needs_pose(config)  # the memory that places each cloud with its pose
        f = config.filter
        self.leveler = Leveler(
            f.tilt_max_age, imu=bool(self.topic), first=f.level_source, needs_pose=self.pose_for
        )
        self.logged = SourceLog(SOURCE_LOG_SEC)
        self.tf_error = ''  # why odom -> base did not level the last cloud
        self.listener = ImuListener(node, self.topic, self.on_imu) if self.topic else None

    @staticmethod
    def _imu(node, config: PerceptionConfig) -> tuple[str, str, str]:
        """Return the IMU topic and frame that level the clouds, or ('', '', why not)."""
        f = config.filter
        if not f.leveled:
            return '', '', f'filter.level_source {f.level_source}'
        first = f.level_source == 'imu'  # the IMU levels every cloud, odom -> base without it
        if not first and not f.imu_fallback:
            return '', '', 'filter.imu_fallback false'
        name = described_imu(node.declare_robot().value)
        if not name:
            if first:
                node.log.error('filter.level_source imu without an IMU: odom -> base TF levels')
            return '', '', 'no IMU in robot.sensors.imus'
        memory = needs_pose(config)
        if memory and not first:  # imu: the IMU levels, odom -> base gives the pose (Leveler)
            return '', '', f'{memory}: the memory needs the odom pose'
        try:
            imu = node.declare_sensors().imu(name)
        except (ConfigError, KeyError) as error:  # the bringup names the problem at launch
            node.log.error('IMU not used for leveling', imu=name, error=str(error))
            return '', '', f'robot.sensors.imu.{name}: {error}'
        return compat.resolve_topic_name(node, imu.topic), imu.frame, ''

    @property
    def source(self) -> str | None:
        """Return the leveling source logged last ('tf', 'imu', '': none; None: no cloud yet)."""
        return self.logged.source

    def describe(self) -> str:
        """Return the leveling sources, for the start log."""
        if not self.config.filter.leveled:
            return 'none (base assumed level without TF)'
        if not self.topic:
            return f'TF only ({self.why_off})'
        return f'IMU {self.topic}, TF' if self.leveler.imu_first else f'TF, IMU {self.topic}'

    def on_imu(self, msg: Imu):
        """Keep one IMU orientation with its header stamp (the cloud's clock, as FAST-LIO's)."""
        o, a = msg.orientation, msg.linear_acceleration
        no_accel = msg.linear_acceleration_covariance[0] == NO_ESTIMATE
        sample = ImuSample(
            to_sec(msg.header.stamp),
            (o.x, o.y, o.z, o.w),
            float(msg.orientation_covariance[0]),
            msg.header.frame_id,
            None if no_accel else (a.x, a.y, a.z),
        )
        self.leveler.add(sample)

    def at(self, stamp: float) -> Level:
        """Return the leveling of a cloud stamped stamp (s)."""
        odom_base = self._odom_base(stamp)  # level_source imu: the pose (and the fallback)
        mount = self._mount() if odom_base is None or self.leveler.imu_first else None
        level = self.leveler.level(odom_base, stamp, mount)
        self._log(level)
        return level

    def close(self):
        """Stop receiving the IMU."""
        if self.listener is not None:
            self.listener.close()
            self.listener = None

    def _odom_base(self, stamp: float):
        """Return odom <- base at the cloud stamp, else the newest one near it, or None."""
        tf, base = self.node.tf, self.node.robot.frames.base
        odom = self.node.robot.frames.odom
        result = tf.lookup(odom, base, to_stamp(stamp))
        if result is not None:
            self.tf_error = ''
            return result.matrix
        result = tf.lookup(odom, base)  # the cloud is newer than the odometry: the newest one
        if result is None:
            self.tf_error = tf.error
            return None
        max_age = self.config.filter.tilt_max_age
        self.tf_error = tf_gap(result.stamp, stamp, max_age)
        if not self.tf_error and self.pose_for and result.age > max_age:
            # the memory places the cloud's points with this pose: no older than before (clock)
            self.tf_error = (
                f'odom -> base {result.age:.2f} s old (filter.tilt_max_age {max_age:g}: '
                f'{self.pose_for} places the cloud with it)'
            )
        return None if self.tf_error else result.matrix

    def _mount(self):
        """Return base <- IMU (the URDF), or None; the robot file's frame wins over the header."""
        sample = self.leveler.newest()
        frame = self.frame or (sample.frame if sample is not None else '')
        return self.node.tf.static(self.node.robot.frames.base, frame) if frame else None

    def _log(self, level: Level):
        """Log the leveling source when it changes (only with an IMU: else TF is the only one)."""
        if not self.topic or not self.logged.changed(level.source, time.monotonic()):
            return
        log, error, first = self.node.log, self.tf_error, self.leveler.imu_first
        roll, pitch = roll_pitch_deg(level.tilt) if level.source else (None, None)
        if level.source == 'imu' and first:
            log.info('leveling with the IMU', imu=self.topic, roll_deg=roll, pitch_deg=pitch)
        elif level.source == 'imu':
            log.warning('odom -> base TF unusable: leveling with the IMU', imu=self.topic,
                        tf=error, roll_deg=roll, pitch_deg=pitch)  # fmt: skip
        elif level.source == 'tf' and first:
            log.warning('IMU unusable: leveling with odom -> base TF', imu=self.topic,
                        reason=level.reason, roll_deg=roll, pitch_deg=pitch)  # fmt: skip
        elif level.source == 'tf':
            log.info('leveling with odom -> base TF', roll_deg=roll, pitch_deg=pitch)
        else:
            log.warning('no roll/pitch: odom -> base TF and the IMU unusable',
                        tf=error, imu=level.reason)  # fmt: skip
