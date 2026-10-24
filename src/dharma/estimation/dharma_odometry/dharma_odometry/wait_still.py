"""
Launch prefix: wait until the IMU is still and level, then exec the estimator.

FAST-LIO and Leg-KILO estimate gravity and the IMU biases from their first IMU samples and
assume the robot does not move. Starting one while the robot stands up or is carried bakes a
wrong gravity into the whole run. Used as a launch prefix, so every respawn waits again:

    wait_still [--params-file FILE]... -- fastlio_mapping --ros-args ...
"""

from __future__ import annotations

import math
import os
import signal
import sys
import time

import rclpy
from sensor_msgs.msg import Imu

from dharma_odometry.core.config import StillConfig
from dharma_odometry.core.still import GateDecision, StillGate
from dharma_utils.ros import SENSOR, DharmaNode, compat

LOG_PERIOD_SEC = 5.0


class StillGateNode(DharmaNode):
    """Collects IMU samples until the core gate releases the estimator start."""

    def __init__(self, **kwargs):
        super().__init__('odometry_gate', **kwargs)
        self.settings = self.declare_config(StillConfig).value
        self.declare_robot()  # the shared robot.* file reaches every node: accept it quietly
        self.gate = StillGate(self.settings, time.monotonic())
        self.decision: GateDecision | None = None
        self.last_log = -LOG_PERIOD_SEC
        topic = self.settings.imu_topic
        self.create_subscription(Imu, topic, self.on_imu, SENSOR)
        self.every(0.2, self.evaluate, steady=True)
        self.log.info(
            'holding the odometry start until the IMU is still',
            imu=topic,
            still_sec=self.settings.still_sec,
            max_tilt_deg=self.settings.max_tilt_deg,
        )

    @property
    def done(self) -> bool:
        """True once the estimator may start."""
        return self.decision is not None and self.decision.release

    def on_imu(self, msg: Imu):
        """Add a sample to the window."""
        w, a = msg.angular_velocity, msg.linear_acceleration
        self.gate.add(time.monotonic(), (w.x, w.y, w.z), (a.x, a.y, a.z))

    def evaluate(self):
        """Ask the gate; log why the start is held now and then."""
        if self.done:
            return
        now = time.monotonic()
        decision = self.gate.decide(now)
        elapsed = now - self.gate.start
        if decision.release and decision.forced:
            self.log.error(
                'not still, starting odometry anyway: expect drift, restart it standing still',
                reason=decision.reason,
                waited_sec=round(elapsed, 1),
            )
        elif decision.release:
            s = decision.stillness
            self.log.info(
                'IMU still, starting odometry',
                gyro_rad_s=round(s.gyro_max, 4),
                acc_rel_std=round(s.acc_rel_std, 4),
                tilt_deg=round(math.degrees(s.tilt), 2),
                waited_sec=round(elapsed, 1),
            )
        elif now - self.last_log >= LOG_PERIOD_SEC:
            self.last_log = now
            self.log.warning('odometry start held', reason=decision.reason)
        self.decision = decision


def split_args(argv: list[str]) -> tuple[list[str], list[str]]:
    """Split `[--params-file F]... -- command...` into (rclpy args, command)."""
    if '--' not in argv:
        raise SystemExit('usage: wait_still [--params-file FILE]... -- COMMAND [ARGS...]')
    i = argv.index('--')
    own, command = argv[:i], argv[i + 1 :]
    if not command:
        raise SystemExit('wait_still: no command after --')
    files = []
    for k, arg in enumerate(own):
        if arg != '--params-file':
            continue
        if k + 1 >= len(own) or not own[k + 1]:
            raise SystemExit('wait_still: --params-file needs a file')
        if not os.path.isfile(own[k + 1]):
            raise SystemExit(f'wait_still: {own[k + 1]} does not exist')
        files.append(own[k + 1])
    if not files:
        return [], command
    return ['--ros-args', *[a for f in files for a in ('--params-file', f)]], command


def _interrupt(*_):
    raise KeyboardInterrupt


def wait(ros_args: list[str]) -> bool:
    """Spin the gate until it releases; return False when interrupted (SIGINT, SIGTERM)."""
    # only our own arguments: the command's --ros-args (node name, params) are not for the gate
    compat.init(args=['wait_still', *ros_args])
    signal.signal(signal.SIGTERM, _interrupt)  # exec resets it for the command
    node = None
    try:
        node = StillGateNode()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        return node.done
    except (KeyboardInterrupt, compat.ExternalShutdownException):
        return False
    finally:
        if node is not None:
            node.destroy_node()
        compat.try_shutdown()


def main(argv=None):
    """Wait for stillness, then replace this process with the command."""
    ros_args, command = split_args(sys.argv[1:] if argv is None else argv)
    if not wait(ros_args):
        return 130
    sys.stdout.flush()
    sys.stderr.flush()
    os.execvp(command[0], command)
    return 0


if __name__ == '__main__':
    sys.exit(main())
