"""Entry point boilerplate: init, spin, stop the callbacks, run the shutdown hooks, clean up."""

from __future__ import annotations

import faulthandler
import signal
import sys

import rclpy

from dharma_utils.config import ConfigError
from dharma_utils.ros import compat

# Python runs a SIGINT / SIGTERM handler only between two spin_once calls: WAKE_UP_SEC only
# bounds how long a stop signal waits on a node with no callback due. Every wake-up of an idle
# node is an empty spin (a wait set built in Python); a busy node returns from spin_once sooner.
WAKE_UP_SEC = 1.0
STOP_TIMEOUT_SEC = 2.0
# After a stop signal the process must be gone this soon (ros2 launch escalates to SIGTERM after
# 5 s and to SIGKILL after 10 s); otherwise every thread's stack goes to stderr and it exits 1.
EXIT_DEADLINE_SEC = 8.0
SIGNALS = (signal.SIGINT, signal.SIGTERM)
EXIT_CONFIG = 78
"""Exit code of a node that refused its configuration at start (EX_CONFIG of sysexits.h)."""


class _StopRequest:
    """SIGINT / SIGTERM handler: raises while the node is built, then only records."""

    def __init__(self, exit_deadline_sec: float | None):
        self.requested = False
        self.interrupt = True
        self.exit_deadline_sec = exit_deadline_sec

    def __call__(self, signum, frame):
        # Raising while spinning could surface inside rclpy's message conversion as a
        # RuntimeError, so once spinning the request is only recorded (interrupt False).
        if not self.requested and self.exit_deadline_sec:
            # a C watchdog thread: it fires even when the main thread is stuck holding the GIL
            faulthandler.dump_traceback_later(self.exit_deadline_sec, exit=True)
        self.requested = True
        if self.interrupt:
            raise KeyboardInterrupt


def run(
    node_factory,
    *,
    threads: int = 1,
    args=None,
    exit_deadline_sec=EXIT_DEADLINE_SEC,
    events: bool = False,
):
    """Create the node, spin it and stop it cleanly on Ctrl-C or SIGTERM."""
    compat.init(args=args)
    stop = _StopRequest(exit_deadline_sec)
    for signum in SIGNALS:
        signal.signal(signum, stop)
    node = executor = None
    try:
        node = node_factory()
        # events: rclpy's EventsExecutor where it exists (DHARMA_EVENTS_EXECUTOR overrides)
        executor = compat.make_executor(threads, events=compat.events_wanted(events))
        if compat.is_events_executor(executor):
            node.log.info('spinning on the events executor', disable=f'{compat.EVENTS_ENV}=0')
        executor.add_node(node)
        stop.interrupt = False
        # Wake up at least every WAKE_UP_SEC so a stop signal is seen by a node without timers.
        while rclpy.ok() and not stop.requested:
            executor.spin_once(timeout_sec=WAKE_UP_SEC)
    except (KeyboardInterrupt, compat.ExternalShutdownException):
        pass
    finally:
        stop.interrupt = False
        try:
            _stop(node, executor)
        finally:
            compat.try_shutdown()
            # The interpreter restores the default handlers on exit: a signal arriving then
            # would end the process with -SIGINT instead of 0.
            for signum in SIGNALS:
                signal.signal(signum, signal.SIG_IGN)


def run_or_exit(node_factory, **kwargs):
    """Run the node; a ConfigError while it starts exits with EXIT_CONFIG and the message (S1)."""
    # a configuration error at start ends the launch (stop_on_config_error) instead of a
    # respawn loop
    try:
        run(node_factory, **kwargs)
    except ConfigError as error:
        print(f'configuration error: {error}', file=sys.stderr, flush=True)
        raise SystemExit(EXIT_CONFIG) from None


def _stop(node, executor):
    """Stop timers and subscriptions, then run the hooks while ROS works, then destroy."""
    finished = executor is None or compat.stop_executor(executor, STOP_TIMEOUT_SEC)
    if node is None:
        return
    if not finished:
        node.log.warning('callbacks still running at shutdown', timeout=STOP_TIMEOUT_SEC)
    if rclpy.ok():
        node.run_shutdown_hooks()
    node.destroy_node()
