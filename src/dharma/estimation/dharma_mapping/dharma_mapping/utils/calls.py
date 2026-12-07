"""Blocking service calls from a service callback (other executor threads take the answer)."""

from __future__ import annotations

from dataclasses import dataclass
import threading
from typing import Any

from rclpy.callback_groups import ReentrantCallbackGroup


@dataclass(frozen=True)
class CallResult:
    """The answer of a service call."""

    response: Any = None
    error: str = ''
    unavailable: bool = False  # the server is not running

    @property
    def ok(self) -> bool:
        """True when the server answered with success (or has no success field)."""
        return self.response is not None and bool(getattr(self.response, 'success', True))

    @property
    def message(self) -> str:
        """The error, or the server's message."""
        return self.error or str(getattr(self.response, 'message', ''))


class Caller:
    """Service clients of one node in a reentrant group, called with a timeout."""

    def __init__(self, node, timeout_sec: float):
        self.node = node
        self.timeout_sec = timeout_sec
        self.group = ReentrantCallbackGroup()

    def client(self, srv_type, name: str):
        """Create a client whose answers are processed in parallel to the caller."""
        return self.node.create_client(srv_type, name, callback_group=self.group)

    def call(self, client, request, timeout_sec: float | None = None) -> CallResult:
        """Call and wait for the answer (needs a multi-threaded executor)."""
        timeout = self.timeout_sec if timeout_sec is None else timeout_sec
        if not client.wait_for_service(timeout_sec=min(timeout, 2.0)):
            return CallResult(error=f'{client.srv_name} not available', unavailable=True)
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            future.cancel()
            return CallResult(error=f'{client.srv_name} timed out after {timeout:.1f} s')
        try:
            return CallResult(future.result())
        except Exception as error:  # a failed call is an answer too
            return CallResult(error=f'{client.srv_name} failed: {error}')
