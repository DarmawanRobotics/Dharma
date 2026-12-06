"""Asynchronous service calls with a deadline, polled from a timer (the node never blocks)."""

from __future__ import annotations


class Call:
    """One service call in flight."""

    def __init__(self, future, deadline: float):
        self.future = future
        self.deadline = deadline

    def poll(self, now: float):
        """Return (finished, response): response None when it failed or timed out."""
        if self.future.done():
            try:
                return True, self.future.result()
            except Exception:
                return True, None
        if now >= self.deadline:
            self.future.cancel()
            return True, None
        return False, None


class Clients:
    """Service clients created on first use, keyed by name."""

    def __init__(self, node):
        self._node = node
        self._clients: dict = {}

    def call(self, srv_type, name: str, request, timeout: float, now: float) -> Call | None:
        """Start a call; None when the service is not available now."""
        client = self._clients.get(name)
        if client is None:
            client = self._clients[name] = self._node.create_client(srv_type, name)
        if not client.service_is_ready():
            return None
        return Call(client.call_async(request), now + timeout)
