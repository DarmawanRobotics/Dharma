"""Entry point boilerplate: init, spin, stop the callbacks, run the shutdown hooks, clean up."""

from __future__ import annotations

import faulthandler
import signal

import rclpy

from dharma_utils.ros import compat

WAKE_UP_SEC = 0.1
STOP_TIMEOUT_SEC = 2.0
# After a stop signal the process must be gone this soon (ros2 launch escalates to SIGTERM after
# 5 s and to SIGKILL after 10 s); otherwise every thread's stack goes to stderr and it exits 1.
EXIT_DEADLINE_SEC = 8.0
SIGNALS = (signal.SIGINT, signal.SIGTERM)


class _StopRequest:
    """
    SIGINT / SIGTERM handler.

    While the node is created it raises KeyboardInterrupt (a constructor may block). Once the
    node spins it only records the request: a Python signal handler runs wherever the main
    thread executes Python code, also inside rclpy's message conversion while a message is
    taken, and an exception raised there surfaces as an rclpy RuntimeError ("Unable to convert
    call argument") instead of KeyboardInterrupt. Later signals (launch forwarding Ctrl-C after
    the terminal sent it) are absorbed the same way while the node stops.

    The first signal also arms the exit deadline: a node stuck in a callback, a shutdown hook or
    a thread the interpreter waits for at exit prints the stack of every thread and exits with 1
    instead of hanging until SIGKILL.
    """

    def __init__(self, exit_deadline_sec: float | None):
        self.requested = False
        self.interrupt = True
        self.exit_deadline_sec = exit_deadline_sec

    def __call__(self, signum, frame):
        if not self.requested and self.exit_deadline_sec:
            # a C watchdog thread: it fires even when the main thread is stuck holding the GIL
            faulthandler.dump_traceback_later(self.exit_deadline_sec, exit=True)
        self.requested = True
        if self.interrupt:
            raise KeyboardInterrupt


def run(node_factory, *, threads: int = 1, args=None, exit_deadline_sec=EXIT_DEADLINE_SEC):
    """
    Create the node, spin it and stop it cleanly on Ctrl-C or SIGTERM.

    exit_deadline_sec: after the first stop signal the process must exit within this time, else
    the stacks of its threads are printed and it exits with 1 (None or 0: no deadline).
    """
    compat.init(args=args)
    stop = _StopRequest(exit_deadline_sec)
    for signum in SIGNALS:
        signal.signal(signum, stop)
    node = executor = None
    try:
        node = node_factory()
        executor = compat.make_executor(threads)
        executor.add_node(node)
        stop.interrupt = False
        # Wake up regularly so the signal handler runs even for nodes without timers.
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
