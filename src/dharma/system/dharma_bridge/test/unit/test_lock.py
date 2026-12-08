"""The bridge's lock: the ingress first, loops that give way, route work outside it, the GIL."""

from __future__ import annotations

import sys
import threading
from types import SimpleNamespace

import pytest

from dharma_bridge.core.asdu import Asdu
from dharma_bridge.core.commands import Command
from dharma_bridge.core.link import Message
from dharma_bridge.core.lock import Lock
from dharma_bridge.core.streams import FrameCounter
from dharma_bridge.core.types import Cause, TypeId
from dharma_bridge.ingress import SWITCH_INTERVAL_SEC, Handlers, Ingress
from dharma_bridge.utils import routes as routes_module
from dharma_bridge.utils.routes import Routes
from dharma_bridge.utils.streams import Streams
from dharma_utils.testing import wait_for

SURE = 2.0  # give way this long at most: a loaded machine may run the waiting thread late


class Counted(Lock):
    """The lock, counting its holds."""

    def __init__(self):
        super().__init__()
        self.holds = 0

    def acquire(self, blocking: bool = True, timeout: float = -1) -> bool:
        got = super().acquire(blocking, timeout)
        self.holds += got
        return got


class Ingress1:
    """A thread that takes the lock through first(), started from under the lock."""

    def __init__(self, lock, order: list):
        self.lock, self.order = lock, order
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        with self.lock.first():
            self.order.append('ingress')

    def come(self):
        """Start the thread and return once it waits for the lock in first()."""
        assert self.lock.held()
        self.thread.start()
        assert wait_for(lambda: self.lock._waiting, 2.0), 'not waiting'


def test_first_goes_before_the_next_turn_of_a_loop_that_gives_way():
    lock, order = Lock(SURE), []
    ingress = Ingress1(lock, order)
    for turn in range(3):
        with lock:
            order.append(turn)
            if turn == 0:
                ingress.come()
        lock.give_way()
    ingress.thread.join(2.0)
    assert order == [0, 'ingress', 1, 2]


def test_unlocked_lets_go_only_a_lock_this_thread_holds():
    lock = Lock()
    with lock.unlocked():  # not held: nothing to let go
        assert not lock.locked()
    assert not lock.locked()
    with lock:
        with lock.unlocked():
            assert not lock.locked() and not lock.held()
        assert lock.held()
    other = threading.Thread(target=lock.acquire)
    other.start()
    other.join(2.0)
    with lock.unlocked():  # another thread's: never released from here
        assert lock.locked()
    lock.release()


def test_pause_lets_a_waiting_thread_in_and_takes_the_lock_again():
    lock, order = Lock(SURE), []
    ingress = Ingress1(lock, order)
    with lock:
        ingress.come()
        lock.pause()
        order.append('after')
        assert lock.held()
    assert order == ['ingress', 'after']


def test_give_way_under_the_lock_waits_for_nothing():
    lock = Lock()
    lock._waiting, lock._turn = 1, None  # a thread waits for this very lock; no turn to wait on
    with lock:
        lock.give_way()  # returns at once: waiting here would block both


# the executor's loops -----------------------------------------------------------------------


def selection(counter: int) -> Message:
    return Message(Asdu(TypeId.C_SS_NA_1, Cause.ACTIVATION, ((0, b'{}'),)), counter)


def test_the_executor_lets_a_waiting_batch_in_between_two_deferred_items():
    lock, order = Lock(SURE), []
    ingress = Ingress1(lock, order)

    def message(event):
        order.append(f'item {event.counter}')
        if event.counter == 1:
            ingress.come()

    def nothing(*_):
        return None

    on = Handlers(nothing, message, nothing, nothing, nothing, nothing)
    deferred = Ingress(None, None, lock, on, SimpleNamespace(), threaded=False)
    deferred._queue.extend([(selection(1), None), (selection(2), None)])
    deferred.run_deferred()
    assert order == ['item 1', 'ingress', 'item 2']


def test_a_frame_lets_a_waiting_thread_in_between_two_segments():
    lock, order = Lock(SURE), []
    ingress = Ingress1(lock, order)

    def send(asdu) -> bool:
        order.append('segment')
        if len(order) == 1:
            ingress.come()
        return True

    streams = Streams.__new__(Streams)
    streams._lock, streams._frames, streams._flush = lock, FrameCounter(), lambda: None
    streams._link = SimpleNamespace(live=True, send=send)
    assert streams._send(TypeId.M_CF_NA_1, bytes(5000))  # several segments
    assert order[:3] == ['segment', 'ingress', 'segment']


# the routes ---------------------------------------------------------------------------------


class Node:
    """The node as Routes sees it: the lock, its subscriptions and flushes."""

    def __init__(self, lock):
        self.lock, self.subscriptions, self.flushes = lock, {}, 0
        self.log = SimpleNamespace(info=lambda *_, **__: None, warning=lambda *_, **__: None)

    def guarded(self, callback):
        return callback

    def create_subscription(self, _kind, topic: str, callback, _qos):
        self.subscriptions[topic] = callback

    def flush(self):
        self.flushes += 1


def outside(out: list, lock, name: str, work):
    """Return work that records whether it ran under the lock."""

    def run(*args):
        out.append((name, lock.held()))
        return work(*args)

    return run


@pytest.fixture
def routes(tmp_path, monkeypatch):
    """Routes of the site yard on disk, the lock held as the commands hold it; what it sent."""
    lock, out = Counted(), SimpleNamespace(sent=[], answers=[], outside=[])

    def finish(_cid: int, ok: bool, msg: str, data=None):
        out.answers.append((lock.held(), ok, msg, data))

    def send(asdu) -> bool:
        out.sent.append((lock.holds, asdu))
        return True

    commands = SimpleNamespace(sites_dir=str(tmp_path), loaded_route_file=str(tmp_path / 'last'))
    config = SimpleNamespace(commands=commands, telemetry=SimpleNamespace(route_max_points=600))
    link = SimpleNamespace(live=True, send=send)
    made = Routes(Node(lock), SimpleNamespace(finish=finish), link, config)
    made.site = 'yard'
    folder = tmp_path / 'yard' / 'routes'
    folder.mkdir(parents=True)
    rows = ''.join(f'{i * 0.1:.1f},0.0,0,0\n' for i in range(3000))
    (folder / '20261015_093012.csv').write_text('x,y,yaw_deg,dwell_sec\n' + rows)
    for name in ('route_info', 'list_routes', 'route_payload'):
        work = outside(out.outside, lock, name, getattr(routes_module, name))
        monkeypatch.setattr(routes_module, name, work)
    return SimpleNamespace(routes=made, lock=lock, out=out)


def test_route_info_reads_and_fits_outside_the_lock(routes):
    with routes.lock:
        routes.routes._info(Command(1, 'route_info', {'file': '20261015_093012.csv'}), 0.0)
    assert routes.out.outside == [('route_info', False)]
    ((held, ok, msg, data),) = routes.out.answers
    assert held and ok and msg == '20261015_093012.csv' and data['points']


def test_list_routes_reads_outside_the_lock(routes):
    with routes.lock:
        routes.routes._list(Command(2, 'list_routes', {}), 0.0)
    assert routes.out.outside == [('list_routes', False)]
    ((held, ok, msg, _),) = routes.out.answers
    assert held and ok and msg == '1 routes in yard'


def test_a_route_is_built_outside_the_lock_and_sealed_one_segment_per_hold(routes):
    points = [(i * 0.1, 0.0, 0.0) for i in range(3000)]
    waypoints = [SimpleNamespace(x=x, y=y, dwell_sec=d) for x, y, d in points]
    routes.routes._node.subscriptions['navigation/waypoints'](SimpleNamespace(waypoints=waypoints))
    assert routes.out.outside == [('route_payload', False)]
    holds = [hold for hold, _ in routes.out.sent]
    assert len(holds) > 2 and len(set(holds)) == len(holds), 'one segment per hold'
    assert routes.routes._node.flushes == len(holds) and not routes.lock.locked()


def test_an_answer_made_outside_the_lock_never_reaches_a_newer_session(routes, monkeypatch):
    link, read = routes.routes._link, routes_module.route_info

    def replaced(*args):  # the ingress opens a new session while the file is read
        link.live = SimpleNamespace()
        return read(*args)

    monkeypatch.setattr(routes_module, 'route_info', replaced)
    with routes.lock:
        routes.routes._info(Command(1, 'route_info', {'file': '20261015_093012.csv'}), 0.0)
    assert routes.out.answers == [], "the old session's answer went to the new one"


def test_a_route_ends_when_the_session_changes_between_two_segments(routes):
    link, send = routes.routes._link, routes.routes._link.send

    def first(asdu) -> bool:  # the ingress opens a new session during the next pause
        link.live = SimpleNamespace()
        return send(asdu)

    link.send = first
    routes.routes.points = [(i * 0.1, 0.0, 0.0) for i in range(3000)]
    with routes.lock:
        routes.routes._get(Command(3, 'get_route', {}), 0.0)
    assert len(routes.out.sent) == 1 and routes.out.answers == []


def test_get_route_answers_on_the_same_session(routes):
    routes.routes.points = [(0.0, 0.0, 0.0), (1.0, 0.0, 5.0)]
    with routes.lock:
        routes.routes._get(Command(4, 'get_route', {}), 0.0)
    assert routes.out.answers == [(True, True, 'route sent', None)]


def test_rename_and_delete_check_and_move_under_the_lock(routes, monkeypatch):
    for name in ('rename_route', 'delete_route'):  # no load_route may start in between
        work = outside(routes.out.outside, routes.lock, name, getattr(routes_module, name))
        monkeypatch.setattr(routes_module, name, work)
    file = '20261015_093012.csv'
    with routes.lock:
        routes.routes._rename(Command(5, 'rename_route', {'file': file, 'to': 'gate'}), 0.0)
        routes.routes._delete(Command(6, 'delete_route', {'file': 'gate.csv'}), 0.0)
    assert routes.out.outside == [('rename_route', True), ('delete_route', True)]
    assert [answer[:3] for answer in routes.out.answers] == [
        (True, True, f'renamed {file} to gate.csv'),
        (True, True, 'deleted gate.csv'),
    ]


# the GIL ------------------------------------------------------------------------------------


class Quiet:
    """A socket nothing arrives on."""

    def __init__(self):
        self.woken = threading.Event()

    def wait(self, timeout: float) -> bool:
        self.woken.wait(timeout)
        return False

    def wake(self):
        self.woken.set()


@pytest.mark.parametrize('threaded', [True, False])
def test_the_switch_interval_is_short_only_while_the_thread_runs(threaded):
    before = sys.getswitchinterval()
    on = Handlers(*[lambda *_: None] * 6)
    ingress = Ingress(Quiet(), None, Lock(), on, SimpleNamespace(), threaded=threaded)
    ingress.start()
    running = sys.getswitchinterval()
    assert ingress.stop()
    assert running == pytest.approx(SWITCH_INTERVAL_SEC if threaded else before)
    assert sys.getswitchinterval() == pytest.approx(before), 'restored'
