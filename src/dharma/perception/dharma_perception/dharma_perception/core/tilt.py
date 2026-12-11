"""Roll and pitch of the base for leveling: odom -> base TF and the robot's IMU (pure)."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import math
import threading

import numpy as np

from dharma_perception.core.config import PerceptionConfig
from dharma_perception.core.filtering import tilt_rotation
from dharma_utils.math import Pose2D, quat_to_matrix
from dharma_utils.robot import RobotProfile

IMU_MAX_TILT_DEG = 30.0
"""A steeper IMU attitude is no robot on its feet: an orientation that is not z-up (REP-145)."""
QUAT_NORM_TOL = 0.1
"""An orientation further from unit norm is none (a driver that fills it with zeros)."""
NO_ESTIMATE = -1.0
"""covariance[0] of a field the IMU does not fill (sensor_msgs/Imu)."""
IMU_GRAVITY_TOL_DEG = 10.0
"""The orientation's up further from the low-passed accelerometer's: the orientation is wrong."""
GRAVITY_TAU = 1.0
"""Time constant (s) of the accelerometer's low-pass: the gait, brakes and turns average out."""
IMU_HISTORY = 512
"""IMU samples kept to find the one at a cloud's stamp (2.5 s at 200 Hz)."""


@dataclass(frozen=True)
class Level:
    """How one cloud is leveled: roll/pitch (None: unknown), odom pose (TF only), source, why."""

    tilt: np.ndarray | None
    pose: Pose2D | None = None
    source: str = ''  # 'tf' or 'imu'; empty: no roll/pitch (BLOCKED unless level_source none)
    reason: str = ''  # why the IMU did not level (or nothing did)


@dataclass(frozen=True)
class ImuSample:
    """One IMU message: header stamp (s), orientation, its covariance[0], frame, accelerometer."""

    stamp: float
    quat: tuple[float, float, float, float]  # (x, y, z, w)
    covariance0: float = 0.0
    frame: str = ''
    accel: tuple[float, float, float] | None = None  # linear_acceleration; None: not given
    gravity: tuple[float, float, float] | None = None  # accel low-passed (Leveler.add)


class Gravity:
    """The accelerometer low-passed over GRAVITY_TAU: the IMU's up, the gait averaged out."""

    def __init__(self, tau: float = GRAVITY_TAU):
        self.tau = tau
        self.mean: np.ndarray | None = None
        self.start = self.last = 0.0
        self.count = 0

    def add(self, stamp: float, accel) -> tuple[float, float, float] | None:
        """Add one reading; return the low-passed one once it spans tau (else None)."""
        a = np.zeros(3) if accel is None else np.asarray(accel, dtype=float).reshape(3)
        if not (np.all(np.isfinite(a)) and a.any()):  # no accelerometer: no cross-check
            self.mean = None
            return None
        dt = stamp - self.last
        if self.mean is None or dt < 0.0 or dt > self.tau:  # first, time back or a gap
            self.mean, self.start, self.count = a, stamp, 0
        self.count += 1
        # the plain mean until tau is covered, then exponential (no first-sample bias)
        alpha = max(min(dt / self.tau, 1.0), 1.0 / self.count)
        self.mean = self.mean + alpha * (a - self.mean)
        self.last = stamp
        return tuple(self.mean) if stamp - self.start >= self.tau else None


def tf_gap(tf_stamp: float, cloud_stamp: float, max_age: float) -> str:
    """Return why odom -> base stamped tf_stamp cannot level the cloud ('': it can)."""
    # Against the cloud's own stamp, not the clock: how late the node reads the cloud does not
    # tilt its points (the S10's clouds are 0.13-0.2 s old when read).
    gap = tf_stamp - cloud_stamp
    if abs(gap) <= max_age:
        return ''
    return f'odom -> base {gap:+.2f} s from the cloud (filter.tilt_max_age {max_age:g})'


def imu_tilt(quat, r_base_imu: np.ndarray, gravity=None) -> tuple[np.ndarray | None, str]:
    """Return the base roll/pitch (3x3, yaw removed) of an IMU orientation, or (None, why)."""
    q = np.asarray(quat, dtype=float).reshape(4)
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or abs(norm - 1.0) > QUAT_NORM_TOL:
        return None, f'IMU orientation is no rotation (norm {norm:.2f})'
    if not q[:3].any():  # geometry_msgs/Quaternion's default: livox_ros_driver2 sends only it
        return None, 'IMU orientation (0, 0, 0, 1), the message default: no orientation'
    world_imu = quat_to_matrix(q)
    off = gravity_angle(world_imu, gravity)
    if off > IMU_GRAVITY_TOL_DEG:
        return None, (
            f"IMU orientation {off:.0f} deg from its accelerometer's gravity "
            f'(max {IMU_GRAVITY_TOL_DEG:.0f}): not an attitude?'
        )
    # world <- base = world <- imu (the orientation) * imu <- base (the mount, inverted)
    world_base = world_imu @ np.asarray(r_base_imu, dtype=float)[:3, :3].T
    tilt = tilt_rotation(world_base)
    angle = math.degrees(math.acos(max(-1.0, min(1.0, float(tilt[2, 2])))))
    if angle > IMU_MAX_TILT_DEG:
        return None, f'IMU tilt {angle:.0f} deg (max {IMU_MAX_TILT_DEG:.0f}): not z-up?'
    return tilt, ''


def gravity_angle(world_imu: np.ndarray, gravity) -> float:
    """Return the angle (deg) from the orientation's up to the accelerometer's (0: none given)."""
    if gravity is None:
        return 0.0
    g = np.asarray(gravity, dtype=float)
    up = np.asarray(world_imu, dtype=float)[2, :3]  # world z in the IMU frame (REP-145: z-up)
    cos = float(up @ g) / (float(np.linalg.norm(up)) * float(np.linalg.norm(g)))
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def roll_pitch_deg(tilt: np.ndarray) -> tuple[float, float]:
    """Return roll and pitch (deg, 0.01) of a roll/pitch rotation, for the logs."""
    r = np.asarray(tilt, dtype=float)
    roll = math.atan2(r[2, 1], r[2, 2])
    pitch = -math.asin(max(-1.0, min(1.0, r[2, 0])))
    return round(math.degrees(roll), 2), round(math.degrees(pitch), 2)


class SourceLog:
    """When to log a change of the leveling source: at most every period s, the last one right."""

    def __init__(self, period: float):
        self.period = period
        self.source: str | None = None  # the source logged last
        self._at = -math.inf

    def changed(self, source: str, now: float) -> bool:
        """Return True to log source at now (monotonic s): not the one logged, period passed."""
        # A change inside the period is not logged and not taken as logged: the next cloud after
        # the period logs the source it has then, so the last line always names the current one.
        if source == self.source or now - self._at < self.period:
            return False
        self.source, self._at = source, now
        return True


def described_imu(robot: RobotProfile) -> str:
    """Return the IMU robot.odometry.imu names, else the first of robot.sensors.imus ('': none)."""
    return robot.odometry.imu or next(iter(robot.sensors.imus), '')


def needs_pose(config: PerceptionConfig) -> str:
    """Return the obstacle memory that needs the odom pose of every cloud ('': none)."""
    # A cloud without odom -> base has no odom pose: the memories would be cleared, and the near
    # field below the lowest beam they cover would look free. Such a robot stays BLOCKED.
    if config.memory.enabled and not config.visibility.enabled:  # the grid works without a pose
        return 'memory.enabled'
    if config.depth.enabled and config.depth.memory_sec > 0.0:
        return 'depth.memory_sec'
    return ''


class Leveler:
    """Roll/pitch of each cloud: odom -> base or the IMU at the cloud's stamp, in either order."""

    def __init__(
        self,
        max_age: float,
        imu: bool = True,
        size: int = IMU_HISTORY,
        first: str = 'tf',
        needs_pose: str = '',
    ):
        self.max_age = max_age
        self.imu = imu  # False: TF only
        self.imu_first = imu and first == 'imu'  # level_source imu: TF levels only without it
        self.needs_pose = needs_pose  # the memory that needs each cloud's odom pose ('': none)
        self._samples: deque[ImuSample] = deque(maxlen=size)
        self._gravity = Gravity()
        self._lock = threading.Lock()  # add() runs on the IMU's own thread

    def add(self, sample: ImuSample):
        """Keep an IMU sample with the accelerometer low-passed up to it (the oldest goes)."""
        with self._lock:
            gravity = self._gravity.add(sample.stamp, sample.accel)
            self._samples.append(replace(sample, gravity=gravity))

    def newest(self) -> ImuSample | None:
        """Return the IMU sample received last, or None before the first."""
        with self._lock:
            return self._samples[-1] if self._samples else None

    def nearest(self, stamp: float) -> ImuSample | None:
        """Return the IMU sample stamped nearest stamp (s), or None before the first."""
        with self._lock:
            samples = tuple(self._samples)
        return min(samples, key=lambda s: abs(s.stamp - stamp), default=None)

    def level(self, odom_base, stamp: float, r_base_imu=None) -> Level:
        """Return the leveling of a cloud from odom -> base (None: no TF) or the IMU mount."""
        pose = None if odom_base is None else Pose2D.from_matrix(odom_base)
        if odom_base is not None and not self.imu_first:
            return Level(tilt_rotation(odom_base), pose, 'tf')
        if pose is None and self.needs_pose:  # a cloud without it would clear the memory
            return Level(None, None, '', f'{self.needs_pose}: the memory needs the odom pose')
        tilt, reason = self._imu(stamp, r_base_imu)
        if tilt is not None:  # the IMU's roll/pitch; x, y and yaw stay odom -> base's
            return Level(tilt, pose, 'imu')
        if odom_base is not None:  # level_source imu, no usable IMU sample: odom -> base levels
            return Level(tilt_rotation(odom_base), pose, 'tf', reason)
        return Level(None, None, '', reason)

    def _imu(self, stamp: float, r_base_imu) -> tuple[np.ndarray | None, str]:
        """Return the base roll/pitch of the IMU sample at stamp, or (None, why)."""
        if not self.imu:
            return None, 'no IMU'
        sample = self.nearest(stamp)
        if sample is None:
            return None, 'no IMU message yet'
        if sample.covariance0 == NO_ESTIMATE:
            return None, 'the IMU gives no orientation (orientation_covariance[0] -1)'
        gap = sample.stamp - stamp
        if abs(gap) > self.max_age:
            return None, f'IMU {gap:+.2f} s from the cloud (filter.tilt_max_age {self.max_age:g})'
        if r_base_imu is None:
            return None, f'no TF to the IMU frame {sample.frame!r}'
        return imu_tilt(sample.quat, r_base_imu, sample.gravity)
