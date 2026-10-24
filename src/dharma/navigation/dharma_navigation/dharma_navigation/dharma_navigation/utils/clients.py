"""Service calls that never block a callback: asynchronous with a timeout and a result callback."""

from __future__ import annotations

from collections.abc import Callable
import threading

from std_srvs.srv import Trigger


class AsyncCall:
    """
    Call a service and report the outcome once: callback(ok, message).

    The answer, a failure, or the timeout (on a timer of the node) ends the call; whichever
    comes first wins and later ones are ignored.
    """

    def __init__(self, node, client, request, timeout_sec: float, callback: Callable):
        self.node, self.client, self.callback = node, client, callback
        self.done = False
        if not client.service_is_ready():
            self._finish(False, f'{client.srv_name} not available')
            return
        self.future = client.call_async(request)
        self.future.add_done_callback(self._on_done)
        self.timer = node.create_timer(timeout_sec, self._on_timeout)

    def _on_done(self, future):
        try:
            result = future.result()
        except Exception as error:
            self._finish(False, f'{self.client.srv_name} failed: {error}')
            return
        if result is None:
            self._finish(False, f'{self.client.srv_name} gave no answer')
        else:
            self._finish(bool(getattr(result, 'success', True)), getattr(result, 'message', ''))

    def _on_timeout(self):
        self.future.cancel()
        self._finish(False, f'{self.client.srv_name} timed out')

    def _finish(self, ok: bool, message: str):
        if self.done:
            return
        self.done = True
        timer = getattr(self, 'timer', None)
        if timer is not None:
            timer.cancel()
            self.node.destroy_timer(timer)
        self.callback(ok, message)


class TriggerHooks:
    """Named Trigger services called together; callback(ok, messages) when all answered."""

    def __init__(self, node, names: tuple[str, ...], group=None):
        self.node = node
        self.clients = [node.create_client(Trigger, n, callback_group=group) for n in names if n]

    def call_all(self, timeout_sec: float, callback: Callable):
        """Call every hook; callback(all ok, [(name, ok, message)]) once all are done."""
        if not self.clients:
            callback(True, [])
            return
        results = []

        def answered(name):
            def on_result(ok, message):
                results.append((name, ok, message))
                if len(results) == len(self.clients):
                    callback(all(r[1] for r in results), results)

            return on_result

        for client in self.clients:
            AsyncCall(self.node, client, Trigger.Request(), timeout_sec, answered(client.srv_name))


def call_and_wait(client, request, timeout_sec: float):
    """
    Call a service and wait for the answer: (response or None, error).

    Only from a callback group other than the client's, on a multi-threaded executor.
    """
    if not client.wait_for_service(timeout_sec=min(timeout_sec, 2.0)):
        return None, f'{client.srv_name} not available'
    done = threading.Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout_sec):
        future.cancel()
        return None, f'{client.srv_name} timed out'
    try:
        return future.result(), ''
    except Exception as error:
        return None, f'{client.srv_name} failed: {error}'
