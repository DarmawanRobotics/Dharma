"""The JPEG feed with fake ffmpeg processes: start, switch, stop, kill, back-off and redaction."""

from __future__ import annotations

import os
import subprocess
import sys
import time

import pytest

from dharma_bridge.core.streams import MIN_FPS
from dharma_bridge.utils import media
from dharma_bridge.utils.media import NICE, STALL_SEC, STOP_SEC, Feed, JpegFeed, Source, popen
from dharma_utils.testing import wait_for

FRONT = Source('front', 'video4', 8.0)
REAR = Source('rear', 'video0', 8.0)
OLD = b'\xff\xd8old\xff\xd9'
NEW = b'\xff\xd8new\xff\xd9'
TOKEN = 'fake-token'  # a test value, as ffmpeg would echo it in its errors
URL = f'rtsp://viewer:{TOKEN}@cams:8554/video4'
UNAUTHORIZED = 'Server returned 401 Unauthorized (authorization failed)'
# a stand-in for ffmpeg: one JPEG on its output, then nothing until it is stopped
SCRIPT = f'import sys, time\nsys.stdout.buffer.write({NEW!r})\nsys.stdout.flush()\ntime.sleep(30)'
STUBBORN = f'import signal\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\n{SCRIPT}'


class FakeProcess:
    """ffmpeg as the feed sees it: two pipes the test writes, an exit code, the signals sent."""

    def __init__(self, stubborn: bool = False):
        self.stubborn = stubborn  # ignores SIGTERM
        self.code = None
        self.signals = []
        out, self._out = os.pipe()
        err, self._err = os.pipe()
        self.stdout, self.stderr = os.fdopen(out, 'rb'), os.fdopen(err, 'rb')

    def write(self, data: bytes):
        os.write(self._out, data)

    def error(self, line: str):
        os.write(self._err, line.encode() + b'\n')

    def exit(self, code: int):
        if self.code is None:
            self.code = code
            os.close(self._out)
            os.close(self._err)

    def poll(self):
        return self.code

    def terminate(self):
        self.signals.append('TERM')
        if not self.stubborn:
            self.exit(-15)

    def kill(self):
        self.signals.append('KILL')
        self.exit(-9)

    def wait(self, timeout=None):
        if self.code is None:
            raise subprocess.TimeoutExpired('ffmpeg', timeout)
        return self.code


class Spawner:
    """The feed's spawn(): keeps the arguments, gives fake processes or raises fail."""

    def __init__(self):
        self.argv, self.processes = [], []
        self.stubborn = False
        self.fail = None

    def __call__(self, argv):
        self.argv.append(argv)
        if self.fail is not None:
            raise self.fail
        self.processes.append(FakeProcess(self.stubborn))
        return self.processes[-1]


class Log:
    """The node's logger as the feed uses it."""

    def __init__(self):
        self.records = []

    def log(self, level: str, message: str, **fields):
        self.records.append((level, message, fields))

    def warnings(self) -> list:
        return [fields for level, _, fields in self.records if level == 'warning']


def command(source: Source) -> list:
    return ['ffmpeg', '-i', f'rtsp://viewer:{TOKEN}@cams:8554/{source.path}']


@pytest.fixture
def spawner():
    made = Spawner()
    yield made
    for process in made.processes:  # ends the reader threads
        process.exit(0)


@pytest.fixture
def log():
    return Log()


@pytest.fixture
def feed(spawner, log):
    return JpegFeed(command, log, secrets=(TOKEN,), spawn=spawner)


def settle(feed: JpegFeed, now: float, condition) -> bool:
    """Poll the feed at now until condition() holds: its reader threads are real."""

    def check() -> bool:
        feed.poll(now)
        return condition()

    return wait_for(check, 2.0)


def streaming(feed: JpegFeed, spawner: Spawner, source: Source, now: float) -> FakeProcess:
    """Want source and return its ffmpeg once a JPEG of it came."""
    feed.want(source)
    feed.poll(now)
    process = spawner.processes[-1]
    process.write(NEW)
    assert settle(feed, now, lambda: feed.state is Feed.STREAMING)
    return process


def test_nothing_runs_without_a_wanted_camera(feed, spawner):
    feed.poll(0.0)
    assert spawner.argv == [] and feed.state is Feed.OFF and feed.take() is None


def test_the_wanted_camera_gives_its_newest_jpeg_once(feed, spawner, log):
    feed.want(FRONT)
    feed.poll(0.0)
    assert spawner.argv == [command(FRONT)] and feed.state is Feed.STARTING
    spawner.processes[0].write(OLD + NEW)  # a burst: the older one is dropped
    assert settle(feed, 0.1, lambda: feed.state is Feed.STREAMING)
    assert feed.take() == NEW and feed.take() is None
    assert [message for _, message, _ in log.records] == ['camera starting', 'camera streaming']


def test_another_camera_or_rate_restarts_ffmpeg(feed, spawner):
    front = streaming(feed, spawner, FRONT, 0.0)
    feed.want(REAR)
    assert feed.take() is None  # nothing of the front camera once the rear one is wanted
    feed.poll(1.0)
    assert front.signals == ['TERM'] and spawner.argv[-1] == command(REAR)
    assert feed.state is Feed.STARTING
    rear = streaming(feed, spawner, REAR, 1.0)
    feed.want(Source('rear', 'video0', 4.0))
    feed.poll(2.0)
    assert rear.signals == ['TERM'] and len(spawner.processes) == 3


def test_no_camera_stops_ffmpeg_and_kills_it_when_it_lingers(feed, spawner, log):
    spawner.stubborn = True
    process = streaming(feed, spawner, FRONT, 0.0)
    feed.want(None)
    feed.poll(5.0)
    assert process.signals == ['TERM'] and feed.state is Feed.OFF
    assert log.records[-1][1] == 'camera stopped'
    feed.poll(5.0 + STOP_SEC - 0.1)
    assert process.signals == ['TERM']
    feed.poll(5.0 + STOP_SEC)
    feed.poll(9.0)
    assert process.signals == ['TERM', 'KILL'] and len(spawner.argv) == 1


def test_a_missing_ffmpeg_is_retried_doubling_to_30_s_and_logged_once(feed, spawner, log):
    spawner.fail = FileNotFoundError(2, 'No such file or directory', 'ffmpeg')
    feed.want(FRONT)
    tries = []
    for now in (step / 2 for step in range(400)):
        before = len(spawner.argv)
        feed.poll(now)
        if len(spawner.argv) > before:
            tries.append(now)
    assert tries == [0, 1, 3, 7, 15, 31, 61, 91, 121, 151, 181]
    assert feed.state is Feed.FAILING and len(log.warnings()) == 1
    assert log.warnings()[0]['reason'] == 'ffmpeg does not start: No such file or directory'


def test_an_ended_ffmpeg_is_logged_without_credentials(feed, spawner, log):
    process = streaming(feed, spawner, FRONT, 0.0)
    process.error(f'password {TOKEN} refused')
    process.error(f'{URL}: {UNAUTHORIZED}')
    process.exit(1)
    assert settle(feed, 3.0, lambda: feed.state is Feed.FAILING)
    warning = log.warnings()[0]
    assert warning['reason'] == 'ffmpeg ended (1)' and warning['retry_sec'] == 1.0
    assert warning['error'] == f'rtsp://***@cams:8554/video4: {UNAUTHORIZED}'
    assert TOKEN not in repr(log.records) and 'viewer' not in repr(log.records)
    feed.poll(3.9)
    assert len(spawner.argv) == 1
    feed.poll(4.0)  # the back-off starts over after a stream
    assert len(spawner.argv) == 2 and feed.state is Feed.FAILING


def test_the_lowest_camera_fps_is_far_from_a_stall():
    assert 1.0 / MIN_FPS < STALL_SEC / 2  # ffmpeg at the lowest rate never looks hung


def test_a_silent_ffmpeg_is_restarted(feed, spawner):
    feed.want(FRONT)
    feed.poll(0.0)
    feed.poll(STALL_SEC)
    assert spawner.processes[0].signals == [] and feed.state is Feed.STARTING
    feed.poll(STALL_SEC + 0.5)
    assert spawner.processes[0].signals == ['TERM'] and feed.state is Feed.FAILING
    feed.poll(STALL_SEC + 1.5)
    assert len(spawner.argv) == 2


def test_close_waits_for_ffmpeg_and_kills_it_when_it_lingers(feed, spawner):
    spawner.stubborn = True
    process = streaming(feed, spawner, FRONT, 0.0)
    feed.close()
    assert process.signals == ['TERM', 'KILL'] and process.code == -9
    feed.poll(1.0)
    assert len(spawner.argv) == 1


def test_popen_runs_a_niced_process_that_close_ends(log):
    started = []

    def spawn(argv):
        started.append(popen(argv))
        return started[-1]

    feed = JpegFeed(lambda source: [sys.executable, '-c', SCRIPT], log, spawn=spawn)
    feed.want(FRONT)
    try:
        assert settle(feed, 0.0, lambda: feed.state is Feed.STREAMING)
        assert feed.take() == NEW
        assert os.getpriority(os.PRIO_PROCESS, started[0].pid) >= NICE
    finally:
        feed.close()
    assert started[0].returncode is not None


def test_popen_pins_ffmpeg_to_the_cpus_given():
    cpus = sorted(os.sched_getaffinity(0))[:1]  # one this test may use
    process = popen([sys.executable, '-c', 'import time; time.sleep(30)'], cpus=cpus)
    try:
        assert os.sched_getaffinity(process.pid) == set(cpus)
        assert os.getpriority(os.PRIO_PROCESS, process.pid) >= NICE
    finally:
        process.kill()
        process.communicate()


@pytest.mark.parametrize('cpus', [(), (1023,)])
def test_popen_keeps_our_cpus_without_any_or_with_none_there(cpus):
    ours = os.sched_getaffinity(0)
    if 1023 in cpus and len(ours) > 1000:
        pytest.skip('this computer has a CPU 1023')
    process = popen([sys.executable, '-c', 'import time; time.sleep(30)'], cpus=cpus)
    try:
        assert os.sched_getaffinity(process.pid) == ours
    finally:
        process.kill()
        process.communicate()


def test_close_waits_once_for_all_lingering_processes(log, monkeypatch):
    monkeypatch.setattr(media, 'STOP_SEC', 0.5)
    started = []

    def spawn(argv):
        started.append(popen(argv))
        return started[-1]

    feed = JpegFeed(lambda source: [sys.executable, '-c', STUBBORN], log, spawn=spawn)
    try:
        for source in (FRONT, REAR, Source('rear', 'video0', 4.0)):  # each ignores SIGTERM
            feed.want(source)
            assert settle(feed, 0.0, lambda: feed.state is Feed.STREAMING)
    finally:
        begin = time.monotonic()
        feed.close()
        took = time.monotonic() - begin
    assert [process.returncode for process in started] == [-9, -9, -9]
    assert took < 2 * media.STOP_SEC  # one wait for the three, not one each
