"""JPEG frames of one camera: ffmpeg reads its RTSP stream only while a session wants them."""

from __future__ import annotations

import contextlib
from dataclasses import dataclass
from enum import Enum
import math
import os
import subprocess
import threading
import time

from dharma_bridge.core.video import JpegSplitter, redact

READ_BYTES = 1 << 16
STOP_SEC = 2.0  # SIGTERM first, SIGKILL when ffmpeg has not ended this long after it
FIRST_RETRY_SEC = 1.0  # a failed ffmpeg starts again after this, doubling up to LAST_RETRY_SEC
LAST_RETRY_SEC = 30.0
STALL_SEC = 10.0  # no JPEG for this long (also after a start): ffmpeg counts as failed
NICE = 10  # ffmpeg yields the CPU to the driver and the bridge


class Feed(Enum):
    """What the camera feed does: nothing, waits for the first JPEG, sends, waits to retry."""

    OFF = 'off'
    STARTING = 'starting'
    STREAMING = 'streaming'
    FAILING = 'failing'


@dataclass(frozen=True)
class Source:
    """One camera to stream: its id, its MediaMTX path and the frame rate."""

    camera: str
    path: str
    fps: float


def popen(argv: list, cpus=()):
    """Start ffmpeg without input, its output and errors as pipes, niced; pinned to cpus if any."""
    process = subprocess.Popen(
        argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE
    )
    # set before ffmpeg has the camera and starts its threads: they inherit both
    with contextlib.suppress(OSError):
        os.setpriority(os.PRIO_PROCESS, process.pid, NICE)
    if cpus:
        with contextlib.suppress(OSError):
            os.sched_setaffinity(process.pid, cpus)
    return process


def chunks(stream):
    """Yield what a pipe gives until it ends, then close it."""
    with contextlib.suppress(OSError, ValueError):
        data = stream.read1(READ_BYTES)
        while data:
            yield data
            data = stream.read1(READ_BYTES)
    with contextlib.suppress(OSError):
        stream.close()


def lines(stream):
    """Yield the lines of a pipe as text until it ends, then close it."""
    with contextlib.suppress(OSError, ValueError):
        for line in iter(stream.readline, b''):
            yield line.decode('utf-8', 'replace').strip()
    with contextlib.suppress(OSError):
        stream.close()


class Reader:
    """One ffmpeg process, read on two threads: the newest JPEG of its output, its last error."""

    def __init__(self, process):
        self.process = process
        self.count = 0  # JPEGs read
        self.error = ''  # the last line ffmpeg wrote on stderr (may hold the URL)
        self._newest = b''
        self._taken = 0
        self._lock = threading.Lock()
        self._threads = [
            threading.Thread(target=read, args=(stream,), daemon=True)
            for read, stream in ((self._frames, process.stdout), (self._errors, process.stderr))
        ]
        for thread in self._threads:
            thread.start()

    def done(self) -> bool:
        """Return True once both pipes ended: every JPEG and error line has been read."""
        return not any(thread.is_alive() for thread in self._threads)

    def take(self) -> bytes | None:
        """Return the newest JPEG once, or None when none came since."""
        with self._lock:
            if self._taken == self.count:
                return None
            self._taken = self.count
            return self._newest

    def _frames(self, stream):
        splitter = JpegSplitter()
        for data in chunks(stream):
            images = splitter.feed(data)
            if images:
                with self._lock:  # the older ones of a burst are dropped
                    self._newest = images[-1]
                    self.count += len(images)

    def _errors(self, stream):
        for line in lines(stream):
            if line:
                self.error = line


class JpegFeed:
    """ffmpeg for the wanted camera only: switched, stopped, restarted with back-off; no waits."""

    def __init__(self, command, log, secrets=(), spawn=popen):
        self._command = command  # Source -> ffmpeg's arguments; never logged (credentials)
        self._log, self._secrets, self._spawn = log, tuple(secrets), spawn
        self.wanted: Source | None = None
        self.state = Feed.OFF
        self._source: Source | None = None  # streamed, or retried after a failure
        self._reader: Reader | None = None
        self._stopping: list = []  # (process, when it gets SIGKILL)
        self._retry_at = 0.0
        self._retry_sec = FIRST_RETRY_SEC
        self._seen = (0, 0.0)  # JPEGs read and when that count last grew

    def want(self, source: Source | None):
        """Ask for source, or for no camera (None); poll() follows."""
        self.wanted = source

    def take(self) -> bytes | None:
        """Return the newest JPEG of the wanted camera once, or None."""
        if self._reader is None or self._source != self.wanted:
            return None
        return self._reader.take()

    def poll(self, now: float):
        """Follow the wanted camera, watch ffmpeg and restart it when due."""
        self._reap(now)
        if self.wanted != self._source:
            self._switch(now)
        elif self._reader is not None:
            self._watch(now)
        if self._source is not None and self._reader is None and now >= self._retry_at:
            self._start(now)

    def close(self):
        """Stop ffmpeg and wait for its end: STOP_SEC in all, then SIGKILL (node shutdown)."""
        self.wanted = self._source = None
        if self._reader is not None:
            self._stop(self._reader.process, 0.0)
            self._reader = None
        deadline = time.monotonic() + STOP_SEC  # one deadline for all, not STOP_SEC each
        for process, _ in self._stopping:
            with contextlib.suppress(subprocess.TimeoutExpired):
                process.wait(max(0.0, deadline - time.monotonic()))
        for process, _ in self._stopping:
            if process.poll() is None:
                with contextlib.suppress(OSError):
                    process.kill()
                process.wait()
        self._stopping = []

    def _switch(self, now: float):
        """Stop what runs and start the wanted camera now, with the first back-off."""
        if self._reader is not None:
            self._stop(self._reader.process, now)
            self._reader = None
        source = self._source = self.wanted
        self._retry_at, self._retry_sec = now, FIRST_RETRY_SEC
        if source is None:
            self._enter(Feed.OFF, 'camera stopped')
        else:
            self._enter(
                Feed.STARTING, 'camera starting', camera=source.camera, path=source.path,
                fps=source.fps,
            )  # fmt: skip

    def _start(self, now: float):
        try:
            process = self._spawn(self._command(self._source))
        except OSError as error:  # no ffmpeg
            self._fail(now, f'ffmpeg does not start: {error.strerror or type(error).__name__}')
            return
        self._reader = Reader(process)
        self._seen = (0, now)

    def _watch(self, now: float):
        reader = self._reader
        count, since = self._seen
        if reader.count > count:
            self._seen = (reader.count, now)
            if self.state != Feed.STREAMING:
                self._retry_sec = FIRST_RETRY_SEC
                self._enter(Feed.STREAMING, 'camera streaming', camera=self._source.camera)
            return
        code = reader.process.poll()
        if code is not None and reader.done():  # its last error line read
            self._fail(now, f'ffmpeg ended ({code})', reader.error)
        elif now - since > STALL_SEC:
            self._fail(now, f'no frame for {STALL_SEC:g} s', reader.error)

    def _fail(self, now: float, reason: str, error: str = ''):
        """Stop ffmpeg and retry after the back-off; logged when the failures begin."""
        if self._reader is not None:
            self._stop(self._reader.process, now)
            self._reader = None
        self._retry_at = now + self._retry_sec
        if self.state != Feed.FAILING:
            self._enter(
                Feed.FAILING, 'camera failed, retrying', level='warning', reason=reason,
                error=redact(error, self._secrets), retry_sec=self._retry_sec,
            )  # fmt: skip
        self._retry_sec = min(2.0 * self._retry_sec, LAST_RETRY_SEC)

    def _enter(self, state: Feed, message: str, level: str = 'info', **fields):
        self.state = state
        self._log.log(level, message, **fields)

    def _stop(self, process, now: float):
        """Send SIGTERM; _reap() sends SIGKILL after STOP_SEC and collects the exit."""
        if process.poll() is None:
            with contextlib.suppress(OSError):
                process.terminate()
            self._stopping.append((process, now + STOP_SEC))

    def _reap(self, now: float):
        left = []
        for process, kill_at in self._stopping:
            if process.poll() is not None:
                continue
            if now >= kill_at:
                with contextlib.suppress(OSError):
                    process.kill()
            left.append((process, kill_at if now < kill_at else math.inf))
        self._stopping = left
