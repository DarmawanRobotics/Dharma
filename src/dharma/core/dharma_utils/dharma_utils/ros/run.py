"""Entry point boilerplate: init, spin, run shutdown hooks while ROS still works, clean up."""

from __future__ import annotations

import signal

import rclpy

from dharma_utils.ros import compat

WAKE_UP_SEC = 0.1


def _raise_interrupt(*_):
    raise KeyboardInterrupt


def run(node_factory, *, threads: int = 1, args=None):
    """Create the node, spin it and stop it cleanly on Ctrl-C or SIGTERM."""
    compat.init(args=args)
    signal.signal(signal.SIGTERM, _raise_interrupt)
    node = None
    try:
        node = node_factory()
        executor = compat.make_executor(threads)
        executor.add_node(node)
        # Wake up regularly so Python signal handlers run even for nodes without timers.
        while rclpy.ok():
            executor.spin_once(timeout_sec=WAKE_UP_SEC)
    except (KeyboardInterrupt, compat.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.run_shutdown_hooks()
            node.destroy_node()
        compat.try_shutdown()
