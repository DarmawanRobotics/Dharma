"""The monitor's ROS side: subscriptions in a background thread, read by the screen."""

from __future__ import annotations

from collections import deque
import os
import threading
import time

from rcl_interfaces.msg import Log
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from dharma_console.core.monitor.panels import LogLine, Received, Watch
from dharma_console.core.monitor.system import SystemReader, SystemSnapshot
from dharma_utils.ros import LATCHED, SENSOR

LOG_DEPTH = 300
ROSOUT = QoSProfile(
    depth=LOG_DEPTH,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)
QOS = {'latched': LATCHED, 'sensor': SENSOR, 'default': 10}


class Listener:
    """Newest message per watched topic, recent /rosout lines and system readings."""

    def __init__(self, watches: list[Watch], namespace: str = '', disk: str = '~'):
        self.node = Node(f'dharma_console_{os.getpid()}', namespace=namespace or '/')
        self.problems: list[str] = []
        self._lock = threading.Lock()
        self._received: dict[str, Received] = {}
        self._logs: deque = deque(maxlen=LOG_DEPTH)
        self._system = SystemReader(disk=disk)
        self._snapshot = self._system.read(processes=False)
        for watch in watches:
            self._subscribe(watch)
        self.node.create_subscription(Log, '/rosout', self._on_log, ROSOUT)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _subscribe(self, watch: Watch) -> None:
        try:
            kind = get_message(watch.type)
        except (AttributeError, ModuleNotFoundError, ValueError) as error:
            self.problems.append(f'{watch.topic}: unknown type {watch.type} ({error})')
            return

        def keep(msg, topic=watch.topic):
            with self._lock:
                self._received[topic] = Received(msg, time.monotonic())

        self.node.create_subscription(kind, watch.topic, keep, QOS.get(watch.qos, LATCHED))

    def _on_log(self, msg: Log) -> None:
        stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        line = LogLine(stamp, int(msg.level), msg.name, msg.msg)
        with self._lock:
            self._logs.append(line)

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception as error:  # the context shut down while spinning
            self.problems.append(f'spin stopped: {error}')

    def received(self) -> dict[str, Received]:
        """Return the newest message per topic."""
        with self._lock:
            return dict(self._received)

    def logs(self) -> list[LogLine]:
        """Return the received log lines, oldest first."""
        with self._lock:
            return list(self._logs)

    def system(self, processes: bool = True) -> SystemSnapshot:
        """Return a fresh system reading (the process scan only when asked)."""
        self._snapshot = self._system.read(processes)
        return self._snapshot

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.executor.shutdown()
        self.node.destroy_node()
