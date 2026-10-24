"""Entry point boilerplate: init, spin, run shutdown hooks while ROS still works, clean up."""

from __future__ import annotations

import signal

import rclpy
from rclpy.executors import (
    ExternalShutdownException,
    MultiThreadedExecutor,
    SingleThreadedExecutor,
)
from rclpy.signals import SignalHandlerOptions

WAKE_UP_SEC = 0.1


def _raise_interrupt(*_):
    raise KeyboardInterrupt


def run(node_factory, *, threads: int = 1, args=None):
    """Create the node, spin it and stop it cleanly on Ctrl-C or SIGTERM."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_interrupt)
    node = None
    try:
        node = node_factory()
        executor = (
            MultiThreadedExecutor(num_threads=threads) if threads > 1 else SingleThreadedExecutor()
        )
        executor.add_node(node)
        # Wake up regularly so Python signal handlers run even for nodes without timers.
        while rclpy.ok():
            executor.spin_once(timeout_sec=WAKE_UP_SEC)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.run_shutdown_hooks()
            node.destroy_node()
        rclpy.try_shutdown()
