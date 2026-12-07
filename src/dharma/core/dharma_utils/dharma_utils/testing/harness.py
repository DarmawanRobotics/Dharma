"""In-process node tests: spin in the background, wait for conditions, call services."""

from __future__ import annotations

import contextlib
import threading
import time


def wait_for(condition, timeout: float, period: float = 0.01) -> bool:
    """Poll condition() until it is true or timeout seconds pass."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(period)
    return bool(condition())


class Spinner:
    """Spin an executor in a background thread while the test drives the nodes."""

    def __init__(self, executor):
        self.executor = executor
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        with contextlib.suppress(Exception):  # the context goes away at the end of a test
            self.executor.spin()

    def call(self, client, request, timeout: float = 10.0):
        """Call a service and return its response."""
        assert wait_for(client.service_is_ready, 5.0), f'{client.srv_name} not available'
        future = client.call_async(request)
        assert wait_for(future.done, timeout), f'{client.srv_name} timed out'
        return future.result()

    def stop(self):
        """Stop spinning."""
        self.executor.shutdown()
        self.thread.join(timeout=5.0)


class Collector:
    """Keep every message received on a topic, through a subscription without QoS events."""

    def __init__(self, node, msg_type, topic: str, qos=10):
        from dharma_utils.ros.compat import no_event_handlers  # ROS only where a node exists

        self.messages: list = []
        self._lock = threading.Lock()
        self.subscription = node.create_subscription(
            msg_type, topic, self._on_msg, qos, event_callbacks=no_event_handlers()
        )

    def _on_msg(self, msg):
        with self._lock:
            self.messages.append(msg)

    @property
    def last(self):
        """The newest message, or None."""
        with self._lock:
            return self.messages[-1] if self.messages else None

    def wait(self, count: int = 1, timeout: float = 5.0) -> bool:
        """Wait until count messages arrived."""
        return wait_for(lambda: len(self.messages) >= count, timeout)
