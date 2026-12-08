"""The bridge's one lock: shared by the executor and the ingress thread, the ingress first."""

from __future__ import annotations

import contextlib
import threading

GIVE_WAY_SEC = 0.005  # a loop waits this long at most for the thread it gives way to


class Lock:
    """A lock whose loops give way to the ingress thread; threading.Lock alone is not fair."""

    # threading.Lock lets the thread that releases it take it again at once, before a thread
    # woken to take it runs: a loop of short holds (the segments of a JPEG) would keep the
    # ingress waiting for all of them. The ingress announces itself (first()); a loop gives way
    # between two holds (give_way(), pause()) until the ingress holds the lock.

    def __init__(self, give_way_sec: float = GIVE_WAY_SEC):
        self._give_way_sec = give_way_sec
        self._lock = threading.Lock()
        self._owner: int | None = None  # the thread that holds the lock
        self._waiting = 0  # threads in first() that do not hold the lock yet
        self._turn = threading.Condition(threading.Lock())

    def acquire(self, blocking: bool = True, timeout: float = -1) -> bool:
        """Take the lock, as threading.Lock.acquire; True once this thread holds it."""
        if not self._lock.acquire(blocking, timeout):
            return False
        self._owner = threading.get_ident()
        return True

    def release(self):
        """Let the lock go."""
        self._owner = None  # first: the next holder sets its own
        self._lock.release()

    def __enter__(self):
        self.acquire()
        return self

    def __exit__(self, *_):
        self.release()

    def locked(self) -> bool:
        """Return True while any thread holds the lock."""
        return self._lock.locked()

    def held(self) -> bool:
        """Return True when this thread holds the lock."""
        return self._owner == threading.get_ident()

    @contextlib.contextmanager
    def first(self):
        """Hold the lock for the block, taken before the next turn of a loop that gives way."""
        with self._turn:
            self._waiting += 1
        try:
            self.acquire()
        finally:
            with self._turn:
                self._waiting -= 1
                self._turn.notify_all()
        try:
            yield
        finally:
            self.release()

    def give_way(self):
        """Between two holds of a loop: wait until a thread waiting in first() holds the lock."""
        if self._waiting and not self.held():  # never while holding it: first() would wait too
            with self._turn:
                self._turn.wait_for(lambda: not self._waiting, self._give_way_sec)

    @contextlib.contextmanager
    def unlocked(self):
        """Let the lock go for the block when this thread holds it: work that shares nothing."""
        if not self.held():
            yield
            return
        self.release()
        try:
            self.give_way()
            yield
        finally:
            self.acquire()

    def pause(self):
        """Let the lock go for a moment when this thread holds it, a thread in first() first."""
        with self.unlocked():
            pass
