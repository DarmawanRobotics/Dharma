from __future__ import annotations

import os
import signal
import subprocess
import sys
import textwrap
import time

import pytest
from std_msgs.msg import String

from dharma_utils.ros import DharmaNode, compat

# A node under load: a 1 kHz timer feeds three subscriptions of its own topic with TF messages
# (their conversion runs Python code, where a signal handler can fire), every message is
# answered, and a slow timer is still in its callback when the signal arrives.
BUSY = textwrap.dedent(
    """
    import sys
    import time

    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    from dharma_utils.ros import DharmaNode, run


    class Busy(DharmaNode):
        def __init__(self):
            super().__init__('busy_' + sys.argv[2])
            topic = 'busy_' + sys.argv[2]
            self.pub = self.create_publisher(TFMessage, topic, 10)
            self.out = self.create_publisher(String, topic + '_out', 10)
            for _ in range(3):
                self.create_subscription(TFMessage, topic, self.on_msg, 10)
            self.every(0.001, self.tick)
            self.every(0.01, self.slow)
            self.add_shutdown_hook(self.on_shutdown)
            print('ready', flush=True)

        def tick(self):
            self.pub.publish(TFMessage(transforms=[TransformStamped()] * 50))

        def on_msg(self, msg):
            self.out.publish(String(data=str(len(msg.transforms))))

        def slow(self):
            time.sleep(0.02)
            self.out.publish(String(data='slow'))

        def on_shutdown(self):
            self.out.publish(String(data='bye'))
            print('hook ran', flush=True)


    run(Busy, threads=int(sys.argv[1]))
    """
)

# A node stuck at shutdown: in a shutdown hook or in a timer callback of the main thread.
STUCK = textwrap.dedent(
    """
    import sys
    import time

    from dharma_utils.ros import DharmaNode, run


    class Stuck(DharmaNode):
        def __init__(self):
            super().__init__('stuck_' + sys.argv[2])
            self.started = False
            if sys.argv[1] == 'hook':
                self.add_shutdown_hook(self.stuck_hook)
            else:
                self.every(0.05, self.stuck_tick)
            print('ready', flush=True)

        def stuck_hook(self):
            time.sleep(60.0)

        def stuck_tick(self):
            if not self.started:
                self.started = True
                print('stuck', flush=True)
                time.sleep(60.0)


    run(Stuck, exit_deadline_sec=1.0)
    """
)

RUNS = 9
BATCH = 3
MARKERS = ('Traceback', 'InvalidHandle', 'Unable to convert', 'Error', 'failed')


def _wait_ready(proc) -> bool:
    """Read stdout up to 'ready' (Foxy's Fast DDS logs shared memory port warnings there)."""
    return any(line.strip() == 'ready' for line in proc.stdout)


def _problems(err: str) -> list:
    """Return the markers of an error in stderr, ignoring the DDS transport log lines."""
    lines = [line for line in err.splitlines() if 'RTPS_' not in line]
    return [m for m in MARKERS if any(m in line for line in lines)]


def _start(threads: int, index: int, events: str = ''):
    # events: DHARMA_EVENTS_EXECUTOR of the process ('1': rclpy's EventsExecutor where it exists)
    env = {k: v for k, v in os.environ.items() if k != compat.EVENTS_ENV}
    if events:
        env[compat.EVENTS_ENV] = events
    name = f'{threads}_{events or "x"}_{index}_{os.getpid()}'
    return subprocess.Popen(
        [sys.executable, '-c', BUSY, str(threads), name],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
    )


def _ready(proc, restart, procs: list):
    """Wait for ready; a node that died before it is started again once (Foxy CI, exit -11)."""
    # This test is about the shutdown: Foxy's rclpy crashed once at start-up in CI (2026-12-09,
    # main 01a717dd), before any SIGINT. A second death fails with the first one's report.
    if _wait_ready(proc):
        return proc
    proc.wait(timeout=10.0)
    first = f'died before ready: exit code {proc.returncode}\nstderr:\n{proc.stderr.read()}'
    again = restart()
    procs.append(again)
    assert _wait_ready(again), first
    return again


def _stop(proc, delay: float, twice: bool):
    """Let a ready node run for delay, send SIGINT (twice: again, as launch does)."""
    time.sleep(delay)
    proc.send_signal(signal.SIGINT)
    if twice:
        time.sleep(0.05)
        proc.send_signal(signal.SIGINT)
    out, err = proc.communicate(timeout=10.0)
    return proc.returncode, out, err


def _kill(procs):
    """Kill what is still running (a failed run must not leave nodes behind)."""
    for proc in procs:
        if proc.poll() is None:
            proc.kill()
            proc.communicate()


@pytest.mark.parametrize(('threads', 'events'), [(1, ''), (4, ''), (1, '1')])
def test_busy_node_stops_cleanly_on_sigint(threads, events):
    results, procs = [], []
    try:
        for start in range(0, RUNS, BATCH):
            batch = [_start(threads, i, events) for i in range(start, start + BATCH)]
            procs += batch
            for i, started in enumerate(batch, start):
                proc = _ready(started, lambda i=i: _start(threads, i, events), procs)
                results.append(_stop(proc, 0.4 + 0.15 * i, twice=i % 2 == 1))
    finally:
        _kill(procs)
    for code, out, err in results:
        report = f'exit code {code}\nstdout:\n{out}\nstderr:\n{err}'
        assert code == 0, report
        assert 'hook ran' in out, report
        assert not _problems(err), report
        on_events = bool(events) and compat.EventsExecutor is not None
        assert ('spinning on the events executor' in out + err) is on_events, report


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def test_publish_after_destroy_is_dropped(ros):
    node = DharmaNode('shutdown_publish_test')
    pub = node.create_publisher(String, 'shutdown_publish_test', 1)
    ran = []
    node.add_shutdown_hook(lambda: ran.append(True))
    node.destroy_node()
    assert node.destroyed
    pub.publish(String(data='late'))  # InvalidHandle without the guard
    node.run_shutdown_hooks()
    assert not ran


@pytest.mark.parametrize(('threads', 'events'), [(1, False), (3, False), (1, True)])
def test_stop_executor_waits_for_running_callbacks(ros, threads, events):
    node = DharmaNode(f'shutdown_executor_test_{threads}_{int(events)}')
    calls = {'started': 0, 'finished': 0}

    def slow():
        calls['started'] += 1
        time.sleep(0.2)
        calls['finished'] += 1

    node.every(0.01, slow)
    executor = compat.make_executor(threads, events=events)
    executor.add_node(node)
    deadline = time.monotonic() + 5.0
    while not calls['started'] and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    assert compat.stop_executor(executor, 2.0)
    assert calls['started'] == calls['finished'] >= 1
    node.destroy_node()


def test_stop_executor_gives_up_after_the_timeout(ros):
    node = DharmaNode('shutdown_timeout_test')
    started = []

    def stuck():
        started.append(True)
        time.sleep(1.0)

    node.every(0.01, stuck)
    executor = compat.make_executor(2)
    executor.add_node(node)
    deadline = time.monotonic() + 5.0
    while not started and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    begin = time.monotonic()
    assert not compat.stop_executor(executor, 0.2)
    assert time.monotonic() - begin < 0.8
    time.sleep(1.0)
    node.destroy_node()


@pytest.mark.parametrize('where', ['hook', 'tick'])
def test_a_stuck_node_exits_after_the_deadline_with_its_stacks(where):
    proc = subprocess.Popen(
        [sys.executable, '-c', STUCK, where, f'{where}_{os.getpid()}'],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=dict(os.environ),
    )
    try:
        assert _wait_ready(proc)
        if where == 'tick':
            assert any(line.strip() == 'stuck' for line in proc.stdout)
        time.sleep(0.2)
        began = time.monotonic()
        proc.send_signal(signal.SIGINT)
        _, err = proc.communicate(timeout=10.0)
        took = time.monotonic() - began
    finally:
        _kill([proc])
    report = f'exit code {proc.returncode} after {took:.1f} s\nstderr:\n{err}'
    assert proc.returncode == 1, report
    assert took < 6.0, report
    assert 'Timeout' in err and f'stuck_{where}' in err, report
