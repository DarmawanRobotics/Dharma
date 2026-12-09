"""Asynchronous service calls with a deadline, polled from a timer (the node never blocks)."""

from __future__ import annotations

from dharma_utils.ros.convert import response_success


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

    def client(self, srv_type, name: str):
        """Return the client of the service name, created now unless it exists."""
        client = self._clients.get(name)
        if client is None:
            client = self._clients[name] = self._node.create_client(srv_type, name)
        return client

    def call(self, srv_type, name: str, request, timeout: float, now: float) -> Call | None:
        """Start a call; None when the service is not available now."""
        client = self.client(srv_type, name)
        if not client.service_is_ready():
            return None
        return Call(client.call_async(request), now + timeout)


class Step:
    """One service call of a chain; an optional step may be missing or fail."""

    def __init__(self, srv_type, name: str, request, required: bool = True, judge=None):
        self.srv_type, self.name, self.request, self.required = srv_type, name, request, required
        self.judge = judge or response_success  # response -> (ok, message)


class Chain:
    """Service calls one after another; the result is that of the last step."""

    def __init__(self, clients: Clients, steps: list, timeout: float, now: float):
        self._clients, self._steps, self._timeout = clients, list(steps), timeout
        self._call: Call | None = None
        self._result = None
        self.sent = False  # a call went out (none to a service that was not available)
        self._start(now)

    def cut(self):
        """Make no call after the one in flight: its answer is the result."""
        del self._steps[1:]

    def poll(self, now: float):
        """Return None while running, then (ok, message, response)."""
        while self._result is None and self._call is not None:
            finished, response = self._call.poll(now)
            if not finished:
                return None
            self._done(self._steps.pop(0), response, now)
        return self._result

    def _start(self, now: float):
        while self._steps:
            step = self._steps[0]
            self._call = self._clients.call(
                step.srv_type, step.name, step.request, self._timeout, now
            )
            if self._call is not None:
                self.sent = True
                return
            self._steps.pop(0)
            if step.required:
                self._result = (False, f'{step.name} is not available', None)
                return
        self._call = None

    def _done(self, step: Step, response, now: float):
        if response is None:
            ok, message = False, f'{step.name} did not answer'
        else:
            ok, message = step.judge(response)
            if not ok and not message:
                message = f'{step.name} failed'
        if (not ok and step.required) or not self._steps:
            self._result = (ok, message, response)
            return
        self._start(now)
