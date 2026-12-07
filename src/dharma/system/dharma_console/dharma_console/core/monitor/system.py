"""The computer at a glance: CPU, memory, temperatures, disk, load and the busiest processes."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import time

from dharma_console.core.monitor.text import Line, fmt, worst
from dharma_health.core.config import SystemConfig
from dharma_health.core.sysinfo import (
    CpuUsage,
    SystemPaths,
    disk_free_gb,
    gpu_load_path,
    gpu_percent,
    memory_kb,
    thermal_zones,
)

TOP_PROCESSES = 6
PYTHONS = ('python', 'python3')
CPU_WINDOW_SEC = 3.0  # the CPU share is averaged over this long
PROC_SAMPLE_SEC = 0.5  # a process scan older than PROC_MAX_AGE_SEC starts with a baseline
PROC_MAX_AGE_SEC = 5.0


@dataclass(frozen=True)
class Proc:
    """One process: its readable name, CPU share of one core (%) and resident memory (MB)."""

    pid: int
    name: str
    cpu: float
    rss_mb: float


@dataclass(frozen=True)
class SystemSnapshot:
    """One reading of the computer."""

    cpu: float | None
    load: float | None
    cores: int
    memory: tuple[int, int] | None
    temps: tuple[tuple[str, float], ...]
    gpu: float | None
    disk_free_gb: float | None
    uptime_sec: float | None
    procs: tuple[Proc, ...]


class SystemReader:
    """Readings with CPU shares since the previous read."""

    def __init__(self, paths: SystemPaths | None = None, proc: str = '/proc', disk: str = '~'):
        self.paths = paths or SystemPaths()
        self.proc = proc
        self.disk = disk
        self.cpu = CpuUsage(self.paths.stat)
        self.gpu = gpu_load_path(self.paths.gpu_patterns)
        self.zones = SystemConfig().thermal_zones
        self._ticks: dict[int, int] = {}
        self._at = time.monotonic()
        self._cpu: float | None = None
        self._cpu_at = -math.inf

    def read(self, processes: bool = True) -> SystemSnapshot:
        """Return a reading; scanning every process for the busiest ones only when asked."""
        temps = tuple(
            (z.type, z.temp_c)
            for z in thermal_zones(self.paths.thermal, self.zones)
            if z.temp_c is not None
        )
        try:
            load = os.getloadavg()[0]
        except OSError:
            load = None
        now = time.monotonic()
        if now - self._cpu_at >= CPU_WINDOW_SEC:
            self._cpu, self._cpu_at = self.cpu.percent(), now
        return SystemSnapshot(
            cpu=self._cpu,
            load=load,
            cores=os.cpu_count() or 1,
            memory=memory_kb(self.paths.meminfo),
            temps=temps,
            gpu=gpu_percent(self.gpu) if self.gpu else None,
            disk_free_gb=disk_free_gb(self.disk),
            uptime_sec=_uptime(os.path.join(self.proc, 'uptime')),
            procs=tuple(self._processes()) if processes else (),
        )

    def _processes(self) -> list[Proc]:
        """Return the busiest processes, sampling a baseline first when the last scan is old."""
        if not self._ticks or time.monotonic() - self._at > PROC_MAX_AGE_SEC:
            self._busiest()
            time.sleep(PROC_SAMPLE_SEC)
        return self._busiest()

    def _busiest(self) -> list[Proc]:
        now, ticks = time.monotonic(), {}
        elapsed = max(now - self._at, 1e-3) * os.sysconf('SC_CLK_TCK')
        page_mb = os.sysconf('SC_PAGE_SIZE') / 1e6
        busy = []
        for pid in _pids(self.proc):
            stat = _stat(os.path.join(self.proc, str(pid)))
            if stat is None:
                continue
            ticks[pid] = stat[0]
            if pid in self._ticks:
                busy.append((100.0 * (stat[0] - self._ticks[pid]) / elapsed, pid, stat[1]))
        self._ticks, self._at = ticks, now
        top = sorted(busy, reverse=True)[:TOP_PROCESSES]
        path = os.path.join
        return [Proc(p, process_name(path(self.proc, str(p))), c, r * page_mb) for c, p, r in top]


def _pids(proc: str) -> list[int]:
    try:
        return [int(n) for n in os.listdir(proc) if n.isdigit()]
    except OSError:
        return []


def _stat(path: str) -> tuple[int, int] | None:
    """Return (utime + stime ticks, resident pages) of /proc/<pid>/stat."""
    try:
        with open(os.path.join(path, 'stat'), encoding='utf-8') as f:
            text = f.read()
        fields = text[text.rindex(')') + 2 :].split()
        return int(fields[11]) + int(fields[12]), int(fields[21])
    except (OSError, ValueError, IndexError):
        return None


def process_name(path: str) -> str:
    """Return a ROS node name (__node:=), a Python script name or the command name."""
    try:
        with open(os.path.join(path, 'cmdline'), 'rb') as f:
            args = [a.decode('utf-8', 'replace') for a in f.read().split(b'\0') if a]
    except OSError:
        args = []
    for arg in args:
        if arg.startswith('__node:='):
            return arg.split(':=', 1)[1]
    if len(args) > 1 and os.path.basename(args[0]).startswith(PYTHONS):
        script = next((a for a in args[1:] if not a.startswith('-')), args[0])
        return os.path.basename(script)
    if args:
        return os.path.basename(args[0])
    try:
        with open(os.path.join(path, 'comm'), encoding='utf-8') as f:
            return f.read().strip()
    except OSError:
        return '?'


def _uptime(path: str) -> float | None:
    try:
        with open(path, encoding='utf-8') as f:
            return float(f.read().split()[0])
    except (OSError, ValueError, IndexError):
        return None


def system_lines(s: SystemSnapshot) -> list[Line]:
    """Return the panel lines of a reading."""
    lines = []
    cpu = f'CPU {fmt(s.cpu, 0)} % ({CPU_WINDOW_SEC:.0f} s), load {fmt(s.load)} / {s.cores} cores'
    busy = None if s.load is None else 100.0 * s.load / max(s.cores, 1)
    lines.append(Line(cpu, worst([_level(s.cpu, 85.0, 95.0), _level(busy, 100.0, 150.0)])))
    if s.memory:
        used, total = s.memory
        share = 100.0 * used / total
        text = f'Memory {fmt(used / 1e6, 1)} / {fmt(total / 1e6, 1)} GB ({fmt(share, 0)} %)'
        lines.append(Line(text, _level(share, 85.0, 95.0)))
    if s.temps:
        hottest = max(t for _, t in s.temps)
        text = ', '.join(f'{name} {fmt(t, 0)}' for name, t in s.temps[:4])
        lines.append(Line(f'Temp (C): {text}', _level(hottest, 75.0, 85.0)))
    if s.gpu is not None:
        lines.append(Line(f'GPU {fmt(s.gpu, 0)} %', _level(s.gpu, 90.0, 99.0)))
    if s.disk_free_gb is not None:
        lines.append(Line(f'Disk free {fmt(s.disk_free_gb, 1)} GB', _low(s.disk_free_gb)))
    if s.uptime_sec is not None:
        lines.append(Line(f'Up {fmt(s.uptime_sec / 3600.0, 1)} h', 'dim'))
    for p in s.procs:
        lines.append(Line(f'{fmt(p.cpu, 0):>4} %  {fmt(p.rss_mb, 0):>5} MB  {p.name}', 'dim'))
    return lines


def _level(value: float | None, warn: float, error: float) -> str:
    if value is None:
        return 'info'
    return 'error' if value >= error else 'warn' if value >= warn else 'ok'


def _low(free_gb: float) -> str:
    return 'error' if free_gb < 1.0 else 'warn' if free_gb < 5.0 else 'ok'
