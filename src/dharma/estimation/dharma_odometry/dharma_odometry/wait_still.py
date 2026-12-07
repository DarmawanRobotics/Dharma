"""Launch prefix: wait until the IMU is still and level, then exec the estimator."""

from __future__ import annotations

import contextlib
import math
import os
import signal
import sys
import time
import traceback

import rclpy
from sensor_msgs.msg import Imu

from dharma_odometry.core.config import StillConfig
from dharma_odometry.core.still import GateDecision, StillGate
from dharma_odometry.imu_axes import ImuAxes
from dharma_utils.ros import SENSOR, DharmaNode, compat

LOG_PERIOD_SEC = 5.0
INTERRUPTED = 130  # SIGINT or SIGTERM while held: the command never runs
REFUSED = 2  # --require-imu and no imu_topic: the estimator would start unchecked


class StillGateNode(DharmaNode):
    """Collects IMU samples until the core gate releases the estimator start."""

    def __init__(self, require_imu: bool = False, **kwargs):
        super().__init__('odometry_gate', **kwargs)
        self.settings = self.declare_config(StillConfig).value
        self.axes = ImuAxes(self)  # reads robot.odometry and the section of its IMU
        self.gate = StillGate(self.settings, time.monotonic())
        self.decision: GateDecision | None = None
        self.last_log = -LOG_PERIOD_SEC
        self.refusal: str | None = None
        topic = self.settings.imu_topic
        if not topic and require_imu:
            self.refusal = 'imu_topic is not set and the estimator initialises from an IMU'
            self.log.error(
                'not starting odometry: set imu_topic, or wait_still:=false to start unchecked',
                reason=self.refusal,
            )
            return
        if not topic:
            self.decision = GateDecision(True, False, 'imu_topic is not set: nothing to wait for')
            self.log.warning('starting odometry unchecked', reason=self.decision.reason)
            return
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
        """Add a sample, in the body axes, to the window."""
        sample = self.axes.sample(msg)
        if sample is None:
            self.gate.skip(self.axes.error)
            return
        self.gate.add(time.monotonic(), *sample)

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
    """Split `[--params-file F]... [--require-imu] -- command...` into (rclpy args, command)."""
    if '--' not in argv:
        raise SystemExit(
            'usage: wait_still [--params-file FILE]... [--require-imu] -- COMMAND [ARGS...]'
        )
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


def requires_imu(argv: list[str]) -> bool:
    """Return whether `--require-imu` comes before `--` (an empty imu_topic refuses the start)."""
    return '--require-imu' in argv[: argv.index('--')] if '--' in argv else False


def wait(ros_args: list[str], require_imu: bool = False) -> int:
    """Spin the gate; return 0 on release, 130 when interrupted, REFUSED without an IMU."""
    # Nothing is torn down: main execs or exits right after. On Foxy, destroying a publisher
    # or subscription matched by a newer distro's participant on the domain can block for good.
    stop: list[int] = []

    def on_signal(signum, _frame):
        stop.append(signum)

    # SIGINT and SIGTERM only set a flag, checked between spins: no exception in rclpy code
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, on_signal)  # exec resets them for the command
    # only our own arguments: the command's --ros-args (node name, params) are not for the gate
    compat.init(args=['wait_still', *ros_args])
    node = StillGateNode(require_imu=require_imu)
    if node.refusal is not None:
        return REFUSED
    executor = compat.make_executor()
    executor.add_node(node)
    # Foxy's rclpy puts its own SIGINT handler in front when an executor is created; it
    # triggers guard conditions inside the signal handler, which can deadlock the
    # process. Ours takes its place again: the spin below wakes every 0.1 s anyway.
    signal.signal(signal.SIGINT, on_signal)
    try:
        while rclpy.ok() and not node.done and not stop:
            executor.spin_once(timeout_sec=0.1)
    except compat.ExternalShutdownException:
        pass  # the context went down from outside: the start was not released
    return 0 if node.done and not stop else INTERRUPTED


def close_on_exec():
    """Keep the gate's DDS sockets and files (every fd above stderr) from the command."""
    fds = '/proc/self/fd'
    for name in os.listdir(fds) if os.path.isdir(fds) else ():
        if int(name) > 2:
            with contextlib.suppress(OSError):  # the fd of the listing itself, closed by now
                os.set_inheritable(int(name), False)


def main(argv=None):
    """Wait for stillness, then replace this process with the command; else exit at once."""
    # the gate's DDS entities are never destroyed (see wait): exec or os._exit end them
    argv = sys.argv[1:] if argv is None else argv
    ros_args, command = split_args(argv)
    try:
        code = wait(ros_args, requires_imu(argv))
    except Exception:  # reported, then the exit below: no teardown, no atexit
        traceback.print_exc()
        code = 1
    sys.stdout.flush()
    sys.stderr.flush()
    if code:
        os._exit(code)  # no atexit: rclpy's own teardown can block like destroy_node
    close_on_exec()
    os.execvp(command[0], command)


if __name__ == '__main__':
    sys.exit(main())
