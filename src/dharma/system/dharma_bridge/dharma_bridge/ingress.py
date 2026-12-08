"""The ingress: datagrams handled as they arrive, on a thread of their own, the STOP first."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
import sys
import threading
import time

from dharma_bridge.core.commands import Command, driver_estop, parse_command
from dharma_bridge.core.elements import decode_triple
from dharma_bridge.core.link import Ended, Message, Opened
from dharma_bridge.core.meter import PAUSE_SEC, Meter
from dharma_bridge.core.types import TypeId

WAIT_SEC = 0.5  # the thread looks at its stop flag at least this often
JOIN_SEC = 2.0  # stop() waits this long for the thread
SWITCH_INTERVAL_SEC = 0.0005  # while the thread runs: the GIL changes hands this soon, not 5 ms
ESTOP, RELEASE = 'estop', 'estop_release'


def never() -> bool:
    """Return False: no STOP waits for the executor."""
    return False


@dataclass(frozen=True)
class Handlers:
    """What the node does with the datagrams, each called under the lock."""

    events: Callable  # events([event]): a link event, handled as the node always did
    message: Callable  # message(Message): one ASDU of the live session
    stick: Callable  # stick(Message) -> bool: one joystick ASDU; True when it was published
    text: Callable  # text(data, address, now): clear text, discovery or a v1 hello
    flush: Callable  # flush(): send what the link has sealed
    trigger: Callable  # trigger(): the executor calls run_deferred() soon (from any thread)
    stops_wait: Callable = never  # stops_wait() -> bool: a STOP calls a service, the executor's


@dataclass(frozen=True)
class Text:
    """A clear-text datagram, left to the executor."""

    data: bytes
    address: tuple


@dataclass
class Batch:
    """The link events of one batch: the fast lane's, and the executor's in order."""

    stops: list = field(default_factory=list)  # (Message, stamp) of each estop command
    stick: tuple | None = None  # (Message, stamp) of the newest joystick
    pings: list = field(default_factory=list)  # (Message, stamp) of each test ASDU
    later: list = field(default_factory=list)  # (event, stamp) for the executor, in order
    held: bool = False  # later holds an event that nothing after it may overtake

    def fast(self) -> list:
        """Return the fast lane's (Message, stamp) in turn: the STOPs, the stick, the pings."""
        return self.stops + ([self.stick] if self.stick else []) + self.pings


def command_of(event) -> Command | None:
    """Return the command of a command ASDU; None for any other event."""
    if not isinstance(event, Message) or event.asdu.type != TypeId.C_NC_NA_1:
        return None
    return parse_command(event.asdu.element)


def barrier(event, command: Command | None, stops_wait: bool = False) -> bool:
    """Return True for an event the executor handles before anything that came after it."""
    if isinstance(event, (Opened, Ended)):
        return True  # the end of a session never undoes a newer STOP
    if command is None:
        return False
    if command.name == RELEASE:
        return True  # nor does a release
    # the driver's emergency_stop is a service call, made on the executor: no stick after it
    # goes out before its hold; a STOP makes that call too while stops_wait (the charge task)
    return driver_estop(command) or (stops_wait and command.name == ESTOP)


def plan(events: list, held: bool = False, stops_wait: bool = False) -> Batch:
    """Split (event, stamp) pairs; from a barrier() on, all wait in order for the executor."""
    batch = Batch(held=held)  # held: the executor has such an event still to handle
    for event, stamp in events:
        command = command_of(event)
        if barrier(event, command, stops_wait):
            batch.held = True
        kind = event.asdu.type if isinstance(event, Message) else None
        if batch.held or kind is None:
            batch.later.append((event, stamp))
        elif command is not None and command.name == ESTOP:
            batch.stops.append((event, stamp))
        elif kind == TypeId.C_TS_NA_1:
            batch.pings.append((event, stamp))
        elif kind == TypeId.C_JS_NA_1 and decode_triple(event.asdu.element) is not None:
            if batch.stick is None or event.counter > batch.stick[0].counter:
                batch.stick = (event, stamp)  # only the newest stick of a batch is driven
        else:
            batch.later.append((event, stamp))
    return batch


class Ingress:
    """Hand the socket's datagrams to the node: from a thread as they arrive, or from its timer."""

    def __init__(
        self, udp, link, lock, handlers: Handlers, log, threaded: bool = True,
        pause_sec: float = PAUSE_SEC,
    ):  # fmt: skip
        self._udp, self._link, self._lock, self._on, self._log = udp, link, lock, handlers, log
        self.meter = Meter(pause_sec=pause_sec)  # pause_sec: drive.joy_timeout_sec
        self._queue: deque = deque()  # (event or Text, stamp) for the executor, in order
        self._held = False  # the queue holds an event that nothing later may overtake
        self._stopping = threading.Event()
        self.failed = False  # the thread died: the node's timer reads the socket again
        self._switch: float | None = None  # the switch interval before the thread started
        self._thread = None
        if threaded:
            self._thread = threading.Thread(target=self._run, name='bridge_ingress', daemon=True)

    @property
    def threaded(self) -> bool:
        """True while the thread reads the socket; False: the node's timer calls read()."""
        return self._thread is not None and not self.failed

    def start(self):
        """Start the thread, if there is one, with the short GIL switch interval it needs."""
        if self._thread is not None:
            self._switch = sys.getswitchinterval()
            sys.setswitchinterval(SWITCH_INTERVAL_SEC)  # the GIL soon after a datagram
            self._thread.start()

    def stop(self) -> bool:
        """Stop the thread, waiting JOIN_SEC at most (never under the lock); True once it ended."""
        self._stopping.set()
        if self._switch is not None:  # the timer alone: Python's own interval, as before
            sys.setswitchinterval(self._switch)
            self._switch = None
        if self._thread is None or not self._thread.is_alive():
            return True
        self._udp.wake()
        self._thread.join(JOIN_SEC)
        if self._thread.is_alive():
            self._log.warning('ingress thread did not stop', wait_sec=JOIN_SEC)
            return False
        return True

    def tick(self, now: float):
        """Read the socket on the node's timer (locked), unless the thread reads it."""
        if not self.threaded:
            self.read(now)

    def read(self, now: float):
        """Read and handle the waiting datagrams in order, as the timer always did (locked)."""
        while self._step():  # first what a failed thread left: nothing may overtake it
            pass
        datagrams = self._udp.receive()
        for data, address, stamp in datagrams:
            if data[:1] == b'{':
                self._safely(Text(data, address), stamp)
                continue
            for event in self._receive(data, address, stamp, now):
                self._safely(event, stamp)
        if datagrams:
            self.meter.batch(len(datagrams))

    def run_deferred(self):
        """Handle what the thread left to the executor, in order, one item per hold of the lock."""
        more = True
        while more:
            with self._lock:
                more = self._step()
            self._lock.give_way()  # a batch of the thread goes before the next item

    def report(self, now: float):
        """Log the meter's lines that are due (locked)."""
        for line in self.meter.report(now):
            self._log.info(line)

    def _step(self) -> bool:
        """Handle the oldest item of the queue (locked); False when it is empty."""
        if not self._queue:
            self._held = False
            return False
        self._safely(*self._queue.popleft())
        self._on.flush()
        return True

    def _dispatch(self, event, stamp: int | None):
        """Handle one link event as the node always did, and measure it (locked)."""
        if not isinstance(event, Message):
            self._on.events([event])
        elif event.asdu.type == TypeId.C_JS_NA_1:
            if self._on.stick(event):
                self.meter.published(stamp)
        else:
            self._on.message(event)
            if event.asdu.type == TypeId.C_NC_NA_1:
                command = parse_command(event.asdu.element)
                if command is not None and command.name == ESTOP:
                    self.meter.stop(command.id, stamp, time.monotonic())

    def _safely(self, item, stamp: int | None):
        try:
            if isinstance(item, Text):
                self._on.text(item.data, item.address, time.monotonic())
            else:
                self._dispatch(item, stamp)
        except Exception:
            self._log.exception('a datagram failed', throttle=5.0)

    def _receive(self, data: bytes, address: tuple, stamp: int | None, now: float) -> list:
        """Return the link's events of one datagram; none when that raised (logged)."""
        try:
            events = self._link.receive(data, address, now)
        except Exception:
            self._log.exception('a datagram failed', throttle=5.0)
            return []
        for event in events:
            if isinstance(event, Message) and event.asdu.type == TypeId.C_JS_NA_1:
                self.meter.arrival(stamp)
        return events

    # the thread ---------------------------------------------------------------------------

    def _run(self):
        try:
            while not self._stopping.is_set():
                if self._udp.wait(WAIT_SEC):
                    self._read_batch()
        except Exception:
            if not self._stopping.is_set():  # else the socket closed under a stopping thread
                self.failed = True  # first: the timer reads the socket from its next tick on
                self._log.exception('ingress thread failed, the 10 ms timer reads the socket')

    def _read_batch(self):
        datagrams = self._udp.receive()
        if not datagrams:
            return
        asked = time.perf_counter()
        with self._lock.first():  # before the next turn of an executor loop that gives way
            waited = time.perf_counter() - asked
            try:
                self._handle(datagrams)
            except Exception:
                self._log.exception('ingress batch failed', throttle=5.0)
            self.meter.batch(len(datagrams), waited)

    def _handle(self, datagrams: list):
        now = time.monotonic()  # after the lock: nothing the executor did is newer
        texts, events = [], []
        for data, address, stamp in datagrams:
            if data[:1] == b'{':  # discovery and v1 denials stay with the executor
                texts.append((Text(data, address), stamp))
                continue
            events += [(event, stamp) for event in self._receive(data, address, stamp, now)]
        try:
            batch = plan(events, self._held, self._on.stops_wait())
        except Exception:
            self._log.exception('ingress plan failed, the executor takes the batch', throttle=5.0)
            batch = Batch(later=events, held=True)
        left = self._fast(batch.fast())
        try:
            self._defer(texts + left + batch.later, batch.held or bool(left))
        finally:
            self._on.flush()  # the answers and the pong leave now, marked EF

    def _fast(self, jobs: list) -> list:
        """Handle the fast lane in turn; after an error, return the rest for the executor."""
        for i, (event, stamp) in enumerate(jobs):
            try:
                self._dispatch(event, stamp)
            except Exception:
                self._log.exception('fast lane failed, the executor takes the rest', throttle=5.0)
                return jobs[i:]
        return []

    def _defer(self, items: list, held: bool):
        if items:
            self._queue.extend(items)
            self._held = self._held or held  # a failed STOP waits there too: nothing overtakes it
            self._on.trigger()
