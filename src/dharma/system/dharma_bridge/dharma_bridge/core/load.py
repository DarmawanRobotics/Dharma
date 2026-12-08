"""The robot computer's load for the app: CPU, memory, the hottest thermal zone and the GPU."""

from __future__ import annotations

from dataclasses import dataclass
from fnmatch import fnmatchcase
import glob
import os

from dharma_bridge.core.state import Load

KIB_PER_GB = 1048576.0  # /proc/meminfo counts KiB; GB are GiB here, as in dharma_health
VALID_TEMP_C = (-40.0, 150.0)  # a zone outside this range is a sensor fault, not a temperature
HEAD_BYTES = 512  # every figure is in the first lines of its file
# Types of the computer's own thermal zones (fnmatch, any case): those of dharma_health's
# system.thermal_zones (CPU, GPU, Tj, x86 package) and the RK3588's soc, bigcore0/1, littlecore,
# center, gpu and npu. Others are not read: a Jetson's PMIC-Die reads 100 degC, and the zone of a
# device such as a Wi-Fi card (iwlwifi_*) is not the computer's and alone takes 1.5 ms per read.
THERMAL_ZONES = ('cpu*', 'gpu*', 'tj*', 'x86_pkg_temp', 'soc*', '*core*', 'center*', 'npu*')


@dataclass(frozen=True)
class LoadPaths:
    """Where the figures are read; thermal (the zone folders) and gpu are glob patterns."""

    stat: str = '/proc/stat'
    meminfo: str = '/proc/meminfo'
    thermal: str = '/sys/class/thermal/thermal_zone*'
    gpu: str = '/sys/class/devfreq/*gpu*/load'


def open_fd(path: str) -> int | None:
    """Return a read-only descriptor of path, or None when it cannot be opened."""
    try:
        return os.open(path, os.O_RDONLY)
    except OSError:
        return None


def opened(pattern: str) -> list[int]:
    """Return descriptors of the files that match a glob pattern and open, in name order."""
    fds = (open_fd(path) for path in sorted(glob.glob(pattern)))
    return [fd for fd in fds if fd is not None]


def read_fd(fd: int | None) -> str:
    """Return the start of an open file, read anew from offset 0, or '' when that fails."""
    if fd is None:
        return ''
    try:  # /proc and /sys make the text again on every read from offset 0
        return os.pread(fd, HEAD_BYTES, 0).decode('ascii', 'replace')
    except OSError:
        return ''


def read_text(path: str) -> str:
    """Return the start of a file without surrounding blanks, or '' when it cannot be read."""
    fd = open_fd(path)
    text = read_fd(fd)
    if fd is not None:
        os.close(fd)
    return text.strip()


def zone_matches(kind: str, types) -> bool:
    """Return True when a thermal zone type matches one of the fnmatch patterns, in any case."""
    return bool(kind) and any(fnmatchcase(kind.lower(), wanted.lower()) for wanted in types)


def opened_zones(pattern: str, types) -> list[tuple[str, int]]:
    """Return (type, temp descriptor) of the zone folders whose type matches, in name order."""
    zones = []
    for folder in sorted(glob.glob(pattern)):
        kind = read_text(os.path.join(folder, 'type'))
        fd = open_fd(os.path.join(folder, 'temp')) if zone_matches(kind, types) else None
        if fd is not None:
            zones.append((kind, fd))
    return zones


def cpu_times(text: str) -> tuple[int, int] | None:
    """Return (idle, total) time of all cores from /proc/stat, iowait counted idle, or None."""
    words = text.split('\n', 1)[0].split()
    if words[:1] != ['cpu']:
        return None
    try:  # user nice system idle iowait irq softirq steal; guest is in user already
        times = [int(word) for word in words[1:9]]
    except ValueError:
        return None
    if len(times) < 4 or min(times) < 0:
        return None
    return sum(times[3:5]), sum(times)


def memory_kib(text: str) -> tuple[int, int] | None:
    """Return (used, total) KiB from /proc/meminfo, used = MemTotal - MemAvailable, or None."""
    values = {}
    for line in text.splitlines():
        name, _, rest = line.partition(':')
        if name in ('MemTotal', 'MemAvailable'):
            try:
                values[name] = int(rest.split()[0])
            except (IndexError, ValueError):
                return None
    total, available = values.get('MemTotal', 0), values.get('MemAvailable', -1)
    if total <= 0 or not 0 <= available <= total:
        return None
    return total - available, total


def hottest_c(texts) -> float | None:
    """Return the hottest plausible temperature [C] of thermal zone readings (milli-C)."""
    temps = []
    for text in texts:
        try:
            temp = int(text) / 1000.0
        except ValueError:
            continue
        if VALID_TEMP_C[0] < temp < VALID_TEMP_C[1]:
            temps.append(temp)
    return max(temps) if temps else None


def gpu_percent(texts) -> float | None:
    """Return the busy share [%] of the first devfreq load reading 'NN@<freq>Hz', or None."""
    for text in texts:
        load, at, _ = text.partition('@')
        try:
            percent = float(int(load))
        except ValueError:
            continue
        if at and 0.0 <= percent <= 100.0:
            return percent
    return None


class LoadReader:
    """Reads the figures from files opened once; the CPU share needs the previous read."""

    def __init__(
        self, paths: LoadPaths | None = None, thermal_zones: tuple[str, ...] = THERMAL_ZONES
    ):
        self.paths = paths = paths or LoadPaths()
        self._stat, self._meminfo = open_fd(paths.stat), open_fd(paths.meminfo)
        zones = opened_zones(paths.thermal, thermal_zones)  # chosen once, by their type
        self.zone_types = tuple(kind for kind, _ in zones)  # of the zones read, in name order
        self._zones = [fd for _, fd in zones]
        self._gpus = opened(paths.gpu)
        self._last: tuple[int, int] | None = None  # (idle, total) of the previous read

    def reset(self):
        """Forget the previous read: the next one has no CPU share."""
        self._last = None

    def read(self) -> Load:
        """Return the figures readable now, None for the others (cpu on the first read)."""
        memory = memory_kib(read_fd(self._meminfo))
        ram = {}
        if memory is not None:
            used, total = memory
            ram = {
                'ram': 100.0 * used / total,
                'ram_used': used / KIB_PER_GB,
                'ram_total': total / KIB_PER_GB,
            }
        return Load(
            cpu=self._cpu(),
            gpu=gpu_percent(read_fd(fd) for fd in self._gpus),
            temp=hottest_c(read_fd(fd) for fd in self._zones),
            **ram,
        )

    def close(self):
        """Close every file; later reads find nothing."""
        for fd in (self._stat, self._meminfo, *self._zones, *self._gpus):
            if fd is not None:
                os.close(fd)
        self._stat = self._meminfo = None
        self._zones, self._gpus, self.zone_types = [], [], ()

    def _cpu(self) -> float | None:
        now = cpu_times(read_fd(self._stat))
        last, self._last = self._last, now
        if now is None or last is None or now[1] <= last[1]:
            return None
        idle = (now[0] - last[0]) / (now[1] - last[1])
        return min(max(100.0 * (1.0 - idle), 0.0), 100.0)
