"""The ingress: the fast lane's order, the executor's queue, the lock, and the timer fallback."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace

import pytest

from dharma_bridge.core.asdu import Asdu
from dharma_bridge.core.drive import Control, Drive
from dharma_bridge.core.elements import (
    decode_json,
    decode_triple,
    encode_json,
    encode_time,
    encode_triple,
)
from dharma_bridge.core.link import Ended, Message, Opened, Refused
from dharma_bridge.core.lock import Lock
from dharma_bridge.core.types import Cause, TypeId
from dharma_bridge.ingress import Handlers, Ingress, plan
from dharma_utils.testing import wait_for

PAD = ('192.0.2.7', 40000)
DEADMAN_SEC = 0.2
KINDS = {TypeId.C_JS_NA_1: 'stick', TypeId.C_TS_NA_1: 'ping', TypeId.C_SS_NA_1: 'select'}


def message(kind: int, element: bytes, counter: int) -> Message:
    return Message(Asdu(kind, Cause.ACTIVATION, ((0, element),)), counter)


def stick(counter: int, vx: float = 0.5) -> Message:
    return message(TypeId.C_JS_NA_1, encode_triple(vx, 0.0, 0.0), counter)


def command(counter: int, cid: int, name: str, args=None) -> Message:
    body = {'id': cid, 'name': name} if args is None else {'id': cid, 'name': name, 'args': args}
    return message(TypeId.C_NC_NA_1, encode_json(body), counter)


def ping(counter: int) -> Message:
    return message(TypeId.C_TS_NA_1, encode_time(5), counter)


def select(counter: int) -> Message:
    return message(TypeId.C_SS_NA_1, b'{}', counter)


def label(event) -> str:
    """Return estop:5 (a command and its id), stick:3 (a kind and its counter), Ended, ..."""
    if not isinstance(event, Message):
        return type(event).__name__
    if event.asdu.type == TypeId.C_NC_NA_1:
        body = decode_json(event.asdu.element)
        return f'{body["name"]}:{body["id"]}'
    return f'{KINDS[event.asdu.type]}:{event.counter}'


def pairs(*events) -> list:
    return [(event, None) for event in events]


# plan ---------------------------------------------------------------------------------------


def test_stops_then_the_newest_stick_then_pings_and_the_rest_later():
    events = [stick(1), command(2, 5, 'estop'), select(3), stick(5), ping(6), stick(4)]
    events += [command(7, 6, 'set_mode'), Refused(PAD, 'busy'), command(8, 7, 'estop')]
    batch = plan(pairs(*events))
    assert [label(e) for e, _ in batch.fast()] == ['estop:5', 'estop:7', 'stick:5', 'ping:6']
    assert [label(e) for e, _ in batch.later] == ['select:3', 'set_mode:6', 'Refused']
    assert not batch.held


@pytest.mark.parametrize(
    'barrier', [Opened('pad', {}, True), Ended('pad', 'stop'), command(2, 9, 'estop_release')]
)
def test_a_session_change_or_a_release_and_all_after_it_wait_in_order(barrier):
    events = [command(1, 1, 'estop'), barrier, command(3, 2, 'estop'), stick(4)]
    batch = plan(pairs(*events))
    assert batch.fast() == [(events[0], None)]
    assert batch.later == pairs(*events[1:]) and batch.held


@pytest.mark.parametrize('args', [None, {'name': 'emergency_stop'}])
def test_the_drivers_emergency_stop_and_all_after_it_wait_in_order(args):
    # its hold comes with the service call, on the executor: no stick may overtake it
    stop = command(2, 9, 'robot_command' if args else 'emergency_stop', args)
    events = [command(1, 1, 'estop'), stop, stick(3), command(4, 2, 'estop')]
    batch = plan(pairs(*events))
    assert batch.fast() == [(events[0], None)]
    assert batch.later == pairs(*events[1:]) and batch.held


def test_another_robot_command_waits_alone():
    events = [command(1, 1, 'robot_command', {'name': 'stand_up'}), stick(2)]
    batch = plan(pairs(*events))
    assert batch.fast() == [(events[1], None)] and not batch.held


def test_while_stops_wait_a_stop_and_all_after_it_wait_in_order():
    events = [stick(1), command(2, 5, 'estop'), stick(3), ping(4)]
    batch = plan(pairs(*events), stops_wait=True)  # the charge task: estop calls the driver
    assert batch.fast() == [(events[0], None)]
    assert batch.later == pairs(*events[1:]) and batch.held


def test_while_the_executor_holds_such_an_event_all_waits():
    batch = plan(pairs(command(1, 1, 'estop'), stick(2)), held=True)
    assert batch.fast() == [] and len(batch.later) == 2 and batch.held


def test_a_broken_stick_is_left_to_the_executor():
    broken = message(TypeId.C_JS_NA_1, b'\x00', 5)
    batch = plan(pairs(stick(1), broken))
    assert batch.stick == (stick(1), None) and batch.later == [(broken, None)]


# the thread ---------------------------------------------------------------------------------


class FakeUdp:
    """Batches handed to the thread one per wait(); wait() blocks until one comes or wake()."""

    def __init__(self):
        self.batches: list = []
        self.cond = threading.Condition()
        self.woken = False
        self.broken = False

    def put(self, *datagrams):
        with self.cond:
            self.batches.append(list(datagrams))
            self.cond.notify_all()

    def wait(self, timeout: float) -> bool:
        with self.cond:
            self.cond.wait_for(lambda: self.batches or self.woken or self.broken, timeout)
            if self.broken:
                raise OSError('broken socket')
            self.woken = False
            return bool(self.batches)

    def wake(self):
        with self.cond:
            self.woken = True
            self.cond.notify_all()

    def receive(self) -> list:
        with self.cond:
            return self.batches.pop(0) if self.batches else []


class FakeLink:
    """Datagrams that stand for the events the test gives them."""

    def __init__(self):
        self.table: dict = {}

    def datagram(self, *events, stamp: int | None = None) -> tuple:
        data = b'#%d' % len(self.table)
        self.table[data] = list(events)
        return data, PAD, stamp

    def receive(self, data: bytes, address: tuple, now: float) -> list:
        return self.table[data]


class Node:
    """The node's side: each call recorded, the lock checked; a Drive behind the sticks."""

    def __init__(self, lock):
        self.lock, self.calls, self.triggers, self.fail = lock, [], 0, set()
        self.charging = False  # stops_wait(): a STOP calls the driver's service now
        self.drive = Drive('handheld', (1.0, 0.5, 1.5), joy_timeout_sec=DEADMAN_SEC)
        fresh = time.monotonic() + 60.0  # fresh all the test long
        self.drive.on_status(Control('remote', 'handheld', False, True, received=fresh))
        self.handlers = Handlers(
            lambda events: self.record(label(events[0])), lambda e: self.record(label(e)),
            self.stick, lambda *_: self.record('text'), lambda: self.record('flush'),
            self.trigger, lambda: self.charging,
        )  # fmt: skip

    def record(self, what: str):
        assert self.lock.locked(), f'{what} without the lock'
        if what in self.fail:
            self.fail.discard(what)
            raise RuntimeError(what)
        self.calls.append(what)

    def stick(self, event: Message) -> bool:
        self.record(label(event))
        values = decode_triple(event.asdu.element)  # as the node: its clock read under the lock
        cmd = self.drive.on_joystick(values, event.counter, time.monotonic(), live=True)
        if cmd is not None:
            self.calls.append(f'cmd {cmd[0]}')
        return cmd is not None

    def trigger(self):
        self.triggers += 1


class Log:
    def __init__(self):
        self.lines: list = []

    def exception(self, message: str, **_):
        self.lines.append(message)

    warning = info = exception


@pytest.fixture
def rig():
    lock = Lock(give_way_sec=2.0)  # a loaded machine may run the waiting thread late
    udp, link, node, log = FakeUdp(), FakeLink(), Node(lock), Log()
    ingress = Ingress(udp, link, lock, node.handlers, log)
    ingress.start()
    yield SimpleNamespace(lock=lock, udp=udp, link=link, node=node, log=log, ingress=ingress)
    assert ingress.stop()


def handled(rig, flushes: int) -> list:
    assert wait_for(lambda: rig.node.calls.count('flush') >= flushes, 2.0), rig.node.calls
    with rig.lock:
        return list(rig.node.calls)


def test_one_batch_stop_first_newest_stick_ping_then_one_flush(rig):
    datagram = rig.link.datagram
    rig.udp.put(
        datagram(stick(1, 0.4)), datagram(Refused(PAD, 'busy')), datagram(command(2, 5, 'estop')),
        (b'{"t":"discover"}', PAD, None), datagram(select(3)), datagram(stick(4)),
        datagram(ping(5)),
    )  # fmt: skip
    assert handled(rig, 1) == ['estop:5', 'stick:4', 'cmd 0.5', 'ping:5', 'flush']
    assert rig.node.triggers == 1
    rig.ingress.run_deferred()  # the executor: clear text first, then in order
    assert rig.node.calls[5:] == ['text', 'flush', 'Refused', 'flush', 'select:3', 'flush']


def test_a_session_change_holds_later_batches_until_the_executor_ran(rig):
    rig.udp.put(rig.link.datagram(Ended('pad', 'stop')))
    handled(rig, 1)
    rig.udp.put(rig.link.datagram(command(1, 7, 'estop')))
    assert handled(rig, 2) == ['flush', 'flush'], 'the STOP must not overtake the end'
    rig.ingress.run_deferred()
    assert rig.node.calls[2:] == ['Ended', 'flush', 'estop:7', 'flush']
    rig.udp.put(rig.link.datagram(command(2, 8, 'estop')))  # nothing held any more
    assert handled(rig, 5)[-2:] == ['estop:8', 'flush']


def test_a_stop_that_calls_a_service_goes_to_the_executor(rig):
    rig.node.charging = True  # never a service call from the thread (Foxy's rclpy, the futures)
    rig.udp.put(rig.link.datagram(command(1, 5, 'estop'), stick(2)))
    assert handled(rig, 1) == ['flush'] and rig.node.triggers == 1
    rig.ingress.run_deferred()
    assert rig.node.calls[1:] == ['estop:5', 'flush', 'stick:2', 'cmd 0.5', 'flush']


def test_a_failed_fast_job_and_the_rest_go_to_the_executor_first(rig):
    rig.node.fail.add('estop:5')
    rig.udp.put(rig.link.datagram(command(1, 5, 'estop'), stick(2)))
    assert handled(rig, 1) == ['flush'] and rig.node.triggers == 1
    rig.udp.put(rig.link.datagram(stick(3)))  # waits behind the failed STOP
    assert handled(rig, 2) == ['flush', 'flush']
    rig.ingress.run_deferred()
    assert rig.node.calls[2:] == [
        'estop:5',
        'flush',
        'stick:2',
        'cmd 0.5',
        'flush',
        'stick:3',
        'cmd 0.5',
        'flush',
    ]
    assert rig.log.lines == ['fast lane failed, the executor takes the rest']


def test_a_deadman_zero_never_follows_a_fresh_stick(rig):
    drive, out = rig.node.drive, rig.node.calls

    def deadman():  # the node's housekeeping, under the lock: its clock read after the lock
        if drive.tick(time.monotonic()) is not None:
            out.append('zero')

    rig.udp.put(rig.link.datagram(stick(1)))
    handled(rig, 1)
    with rig.lock:  # housekeeping holds the lock as a fresh stick arrives
        rig.udp.put(rig.link.datagram(stick(2, 0.25)))
        time.sleep(1.5 * DEADMAN_SEC)  # the stick waits longer than the deadman
        deadman()  # due for the first stick: before the fresh one
    handled(rig, 2)
    with rig.lock:
        deadman()  # right after the fresh stick: none, its clock was read after the lock
    assert out == ['stick:1', 'cmd 0.5', 'flush', 'zero', 'stick:2', 'cmd 0.25', 'flush']
    time.sleep(1.25 * DEADMAN_SEC)
    with rig.lock:
        deadman()
    assert out[-1] == 'zero'


def test_a_datagram_that_fails_spoils_nothing_else(rig):
    stop = rig.link.datagram(command(1, 5, 'estop'))
    rig.udp.put(stop, (b'#unknown', PAD, None), rig.link.datagram(ping(2)))  # KeyError between
    assert handled(rig, 1) == ['estop:5', 'ping:2', 'flush']
    assert rig.log.lines == ['a datagram failed'] and rig.ingress.threaded


def test_a_failed_batch_is_logged_and_the_thread_goes_on(rig):
    rig.node.fail.add('flush')
    rig.udp.put(rig.link.datagram(ping(1)))
    assert wait_for(lambda: rig.log.lines == ['ingress batch failed'], 2.0)
    rig.udp.put(rig.link.datagram(ping(2)))
    assert handled(rig, 1) == ['ping:1', 'ping:2', 'flush'] and rig.ingress.threaded


def test_a_dead_thread_leaves_the_socket_to_the_timer(rig):
    rig.udp.broken = True
    rig.udp.wake()
    assert wait_for(lambda: rig.ingress.failed, 2.0)
    assert not rig.ingress.threaded
    assert rig.log.lines == ['ingress thread failed, the 10 ms timer reads the socket']
    rig.udp.broken = False
    rig.udp.put(rig.link.datagram(stick(1)), rig.link.datagram(command(2, 5, 'estop')))
    with rig.lock:
        rig.ingress.tick(time.monotonic())
    assert rig.node.calls == ['stick:1', 'cmd 0.5', 'estop:5'], 'in order, as the timer did'


def test_the_timer_handles_what_a_dead_thread_left_before_anything_new(rig):
    rig.udp.put(rig.link.datagram(Ended('pad', 'stop')))
    handled(rig, 1)  # the end waits for the executor
    rig.udp.broken = True
    rig.udp.wake()
    assert wait_for(lambda: rig.ingress.failed, 2.0)
    rig.udp.broken = False
    rig.udp.put(rig.link.datagram(command(1, 5, 'estop')))
    with rig.lock:
        rig.ingress.tick(time.monotonic())
    assert rig.node.calls == ['flush', 'Ended', 'flush', 'estop:5']
    rig.ingress.run_deferred()  # the guard condition comes too late: nothing left
    assert rig.node.calls[-1] == 'estop:5'


def test_the_timer_leaves_the_socket_to_a_running_thread(rig):
    with rig.lock:
        rig.udp.put(rig.link.datagram(ping(1)))
        assert wait_for(lambda: not rig.udp.batches, 2.0)  # the thread has it, waits for the lock
        rig.udp.put(rig.link.datagram(ping(2)))
        rig.ingress.tick(time.monotonic())
        assert rig.node.calls == []
    assert handled(rig, 2) == ['ping:1', 'flush', 'ping:2', 'flush']


def test_a_batch_goes_before_the_next_turn_of_an_executor_loop(rig):
    with rig.lock:  # a loop of the executor (a JPEG's segments) holds it as a datagram arrives
        rig.udp.put(rig.link.datagram(ping(1)))
        assert wait_for(lambda: rig.lock._waiting, 2.0), 'the thread does not announce itself'
    rig.lock.give_way()
    with rig.lock:
        assert rig.node.calls == ['ping:1', 'flush']


def test_without_the_thread_the_timer_reads_in_order():
    lock, udp, link = Lock(), FakeUdp(), FakeLink()
    node = Node(lock)
    ingress = Ingress(udp, link, lock, node.handlers, Log(), threaded=False)
    ingress.start()
    assert not ingress.threaded and ingress.stop()
    datagram = link.datagram
    udp.put(datagram(stick(1)), datagram(command(2, 5, 'estop')), datagram(stick(3)))
    with lock:
        ingress.tick(time.monotonic())
    assert node.calls == ['stick:1', 'cmd 0.5', 'estop:5', 'stick:3', 'cmd 0.5']
    assert node.triggers == 0


def test_stop_ends_a_waiting_thread_at_once(rig):
    start = time.monotonic()
    assert rig.ingress.stop()
    assert time.monotonic() - start < 0.4  # sooner than the thread's own 0.5 s wait
    assert rig.log.lines == []


def test_the_copies_of_a_stop_are_counted_and_logged_once(rig):
    rig.udp.put(rig.link.datagram(command(1, 5, 'estop'), stamp=time.time_ns()))
    rig.udp.put(rig.link.datagram(command(2, 5, 'estop'), command(3, 5, 'estop')))
    handled(rig, 2)
    with rig.lock:
        rig.ingress.report(time.monotonic() + 1.0)
        rig.ingress.report(time.monotonic() + 2.0)
    (line,) = rig.log.lines
    assert line.startswith('estop id=5 recv_ns=') and line.endswith(' copies=3')
