"""The computer's load from fake /proc and /sys files, and its sampler with a fake node."""

from __future__ import annotations

import pytest

from dharma_bridge.core.load import (
    THERMAL_ZONES,
    LoadPaths,
    LoadReader,
    cpu_times,
    gpu_percent,
    hottest_c,
    memory_kib,
    zone_matches,
)
from dharma_bridge.core.state import Load
from dharma_bridge.utils.load import LoadSampler

# The S10 Pro's NOS computer (RK3588, 16 GB), as read on the robot: memory, thermal zones
MEMINFO = (
    'MemTotal:       16067116 kB\n'
    'MemFree:        10024624 kB\n'
    'MemAvailable:   13561364 kB\n'
    'Buffers:          102400 kB\n'
)
S10_ZONES = (
    ('soc-thermal', '47153'),
    ('bigcore0-thermal', '48076'),
    ('bigcore1-thermal', '48076'),
    ('littlecore-thermal', '48076'),
    ('center-thermal', '45307'),
    ('gpu-thermal', '45307'),
    ('npu-thermal', '46230'),
)
# A Jetson (dharma_health's test_system.py): PMIC-Die reads 100 degC whatever the heat
JETSON_ZONES = (('CPU-therm', '52000'), ('GPU-therm', '48500'), ('PMIC-Die', '100000'))
# An Intel PC: the hottest zone is the Wi-Fi card's, which also takes 1.5 ms to read
PC_ZONES = (
    ('acpitz', '27800'),
    ('INT3400 Thermal', '20000'),
    ('TCPU', '34050'),
    ('iwlwifi_1', '53000'),
    ('x86_pkg_temp', '35000'),
)


def stat(user: int, system: int, idle: int, iowait: int, softirq: int = 0) -> str:
    """Return a /proc/stat with the given times of all cores (and one core line)."""
    return (
        f'cpu  {user} 0 {system} {idle} {iowait} 0 {softirq} 0 0 0\n'
        'cpu0 1 2 3 4 5 6 7 8 9 10\n'
        'intr 123456 0 0\n'
    )


def fake_system(root, zones=S10_ZONES, gpu='0@300000000Hz'):
    """Write fake /proc and /sys files under root (None: that file missing); return paths."""
    (root / 'stat').write_text(stat(100, 50, 800, 50))
    (root / 'meminfo').write_text(MEMINFO)
    for index, (kind, temp) in enumerate(zones):
        zone = root / 'thermal' / f'thermal_zone{index}'
        zone.mkdir(parents=True)
        (zone / 'type').write_text(kind + '\n')
        if temp is not None:
            (zone / 'temp').write_text(temp + '\n')
    for name, text in (('fb000000.gpu', gpu), ('fdab0000.npu', '100@1000000000Hz')):
        device = root / 'devfreq' / name
        device.mkdir(parents=True)
        if text is not None:
            (device / 'load').write_text(text + '\n')
    return LoadPaths(
        stat=str(root / 'stat'),
        meminfo=str(root / 'meminfo'),
        thermal=str(root / 'thermal' / 'thermal_zone*'),
        gpu=str(root / 'devfreq' / '*gpu*' / 'load'),
    )


def test_cpu_times_count_iowait_as_idle():
    assert cpu_times(stat(100, 50, 800, 50, 7)) == (850, 1007)
    assert cpu_times('cpu  1 2 3 4\n') == (4, 10)  # an old kernel: four fields


@pytest.mark.parametrize(
    'text',
    [
        '',
        '\n',
        'cpu0 1 2 3 4 5 6 7 8\n',  # one core, not all of them
        'intr 1 2 3 4 5\n',
        'cpu  1 2 3\n',
        'cpu  1 2 x 4 5 6 7 8\n',
        'cpu  1 2 -3 4 5 6 7 8\n',
        '\x00\x01garbage',
    ],
)
def test_cpu_times_of_garbage(text):
    assert cpu_times(text) is None


def test_memory_used_is_total_minus_available():
    assert memory_kib(MEMINFO) == (16067116 - 13561364, 16067116)


@pytest.mark.parametrize(
    'text',
    [
        '',
        'MemTotal:       16067116 kB\nMemFree:        10024624 kB\n',  # no MemAvailable
        'MemAvailable:   13561364 kB\n',
        'MemTotal:       lots kB\nMemAvailable:   13561364 kB\n',
        'MemTotal:\nMemAvailable:   13561364 kB\n',
        'MemTotal:       0 kB\nMemAvailable:   0 kB\n',
        'MemTotal:       100 kB\nMemAvailable:   200 kB\n',
        'MemTotal:       100 kB\nMemAvailable:   -1 kB\n',
    ],
)
def test_memory_of_garbage(text):
    assert memory_kib(text) is None


def test_hottest_of_several_zones():
    assert hottest_c(['47153\n', '48076\n', '45307\n']) == pytest.approx(48.076)
    assert hottest_c(['-5000\n', '-12000\n']) == pytest.approx(-5.0)


def test_hottest_skips_unreadable_and_implausible_zones():
    readings = ['', 'n/a\n', '250000\n', '-273000\n', '41500\n', '�\n']
    assert hottest_c(readings) == pytest.approx(41.5)
    assert hottest_c(['', 'garbage', '200000']) is None
    assert hottest_c([]) is None


@pytest.mark.parametrize(
    ('texts', 'percent'),
    [
        (['23@800000000Hz\n'], 23.0),
        (['0@300000000Hz\n'], 0.0),
        (['100@1000000000Hz\n'], 100.0),
        (['', 'x@1Hz\n', '42@600000000Hz\n'], 42.0),  # the first one that reads
        (['42\n'], None),  # not the devfreq load format
        (['150@1Hz\n'], None),
        (['-1@1Hz\n'], None),
        (['@300000000Hz\n'], None),
        ([], None),
    ],
)
def test_gpu_percent(texts, percent):
    assert gpu_percent(texts) == percent


def test_first_read_has_no_cpu_the_second_has(tmp_path):
    paths = fake_system(tmp_path)
    reader = LoadReader(paths)
    first = reader.read()
    assert first.cpu is None
    assert first.ram == pytest.approx(100.0 * 2505752 / 16067116)
    assert first.ram_used == pytest.approx(2505752 / 1048576)
    assert first.ram_total == pytest.approx(16067116 / 1048576)
    assert first.temp == pytest.approx(48.076) and first.gpu == 0.0
    # 500 jiffies later, 350 of them idle (iowait included): 30 % busy
    (tmp_path / 'stat').write_text(stat(160, 90, 1100, 100, 50))
    assert reader.read().cpu == pytest.approx(30.0)
    reader.close()


def test_reset_starts_a_new_interval(tmp_path):
    reader = LoadReader(fake_system(tmp_path))
    reader.read()
    (tmp_path / 'stat').write_text(stat(160, 90, 1100, 100))
    reader.reset()
    assert reader.read().cpu is None
    (tmp_path / 'stat').write_text(stat(260, 90, 1100, 100))
    assert reader.read().cpu == pytest.approx(100.0)
    reader.close()


def test_no_cpu_while_the_counters_stand_still_or_jump_back(tmp_path):
    reader = LoadReader(fake_system(tmp_path))
    reader.read()
    assert reader.read().cpu is None  # the same counters
    (tmp_path / 'stat').write_text(stat(10, 5, 80, 5))
    assert reader.read().cpu is None  # counters lower than before
    (tmp_path / 'stat').write_text(stat(60, 5, 130, 5))
    assert reader.read().cpu == pytest.approx(50.0)  # measured again from there
    reader.close()


@pytest.mark.parametrize(
    ('later', 'percent'),
    [
        (stat(50, 50, 1000, 50), 0.0),  # idle grew by more than the total: not below 0
        (stat(400, 50, 700, 50), 100.0),  # idle fell: not above 100
    ],
)
def test_cpu_share_stays_within_0_and_100(tmp_path, later, percent):
    reader = LoadReader(fake_system(tmp_path))
    reader.read()
    (tmp_path / 'stat').write_text(later)
    assert reader.read().cpu == pytest.approx(percent)
    reader.close()


def test_missing_files_leave_every_figure_out(tmp_path):
    missing = tmp_path / 'nothing'
    paths = LoadPaths(
        stat=str(missing / 'stat'),
        meminfo=str(missing / 'meminfo'),
        thermal=str(missing / 'thermal_zone*'),
        gpu=str(missing / '*gpu*' / 'load'),
    )
    reader = LoadReader(paths)
    assert reader.read() == Load() and reader.read() == Load()
    reader.close()


def test_garbage_files_leave_their_figures_out(tmp_path):
    zones = (('soc-thermal', 'garbage'), ('bigcore0-thermal', '999999999'))
    paths = fake_system(tmp_path, zones, gpu='busy')
    (tmp_path / 'stat').write_text('nothing here\n')
    (tmp_path / 'meminfo').write_text('\x00\xff\xfe')
    reader = LoadReader(paths)
    reader.read()
    assert reader.read() == Load()
    reader.close()


def test_a_missing_zone_or_gpu_load_leaves_only_that_out(tmp_path):
    zones = (('soc-thermal', None), ('bigcore0-thermal', '51000'), ('gpu-thermal', None))
    reader = LoadReader(fake_system(tmp_path, zones, gpu=None))
    load = reader.read()
    assert load.temp == pytest.approx(51.0) and load.gpu is None and load.ram is not None
    assert reader.zone_types == ('bigcore0-thermal',)
    reader.close()


def test_the_files_are_found_once(tmp_path):
    reader = LoadReader(fake_system(tmp_path, (('soc-thermal', '40000'),)))
    zone = tmp_path / 'thermal' / 'thermal_zone9'
    zone.mkdir()
    (zone / 'type').write_text('cpu-thermal\n')
    (zone / 'temp').write_text('90000\n')  # a zone that appears later is not looked for
    assert reader.read().temp == pytest.approx(40.0)
    reader.close()


def test_every_zone_of_the_s10_is_read(tmp_path):
    """The default types take all seven sensors of the RK3588: CPU clusters, GPU, NPU, SoC."""
    reader = LoadReader(fake_system(tmp_path))
    assert reader.zone_types == tuple(kind for kind, _ in S10_ZONES)
    assert reader.read().temp == pytest.approx(48.076)
    reader.close()


@pytest.mark.parametrize(
    ('zones', 'read', 'temp'),
    [(JETSON_ZONES, ('CPU-therm', 'GPU-therm'), 52.0), (PC_ZONES, ('x86_pkg_temp',), 35.0)],
    ids=['jetson', 'pc'],
)
def test_temp_only_from_the_computers_own_zones(tmp_path, zones, read, temp):
    """Not the hottest zone of all: PMIC-Die's 100 degC, a Wi-Fi card's 53 degC are left out."""
    reader = LoadReader(fake_system(tmp_path, zones))
    assert reader.zone_types == read
    assert reader.read().temp == pytest.approx(temp)
    reader.close()


@pytest.mark.parametrize(
    ('kind', 'read'),
    [
        ('cpu-thermal', True),  # a Raspberry Pi, a Jetson Orin
        ('Tj-therm', True),
        ('soc0-thermal', True),  # a Jetson Orin
        ('PMIC-Die', False),
        ('iwlwifi_1', False),
        ('acpitz', False),
        ('thermal-fan-est', False),  # a Jetson's estimate for its fan
        ('', False),  # a zone whose type cannot be read
    ],
)
def test_default_zone_types(kind, read):
    assert zone_matches(kind, THERMAL_ZONES) is read


def test_zone_types_match_in_any_case_and_need_a_type(tmp_path):
    zones = (('X86_PKG_TEMP', '35000'), ('cpu-thermal', '41000'))
    paths = fake_system(tmp_path, zones)
    (tmp_path / 'thermal' / 'thermal_zone1' / 'type').unlink()
    reader = LoadReader(paths, thermal_zones=('x86_pkg_TEMP', '*'))
    assert reader.zone_types == ('X86_PKG_TEMP',)
    assert reader.read().temp == pytest.approx(35.0)
    reader.close()


def test_no_zone_types_no_temp(tmp_path):
    reader = LoadReader(fake_system(tmp_path), thermal_zones=())
    load = reader.read()
    assert reader.zone_types == () and load.temp is None and load.ram is not None
    reader.close()


def test_close_leaves_nothing_to_read(tmp_path):
    reader = LoadReader(fake_system(tmp_path))
    reader.close()
    reader.close()
    assert reader.read() == Load() and reader.zone_types == ()


class Timer:
    def __init__(self, period, callback):
        self.period, self.callback = period, callback


class Node:
    def __init__(self):
        self.timers, self.destroyed = [], []

    def every(self, period, callback, steady=False):
        assert steady  # a jump of the ROS clock must not stop or hurry it
        self.timers.append(Timer(period, callback))
        return self.timers[-1]

    def destroy_timer(self, timer):
        self.destroyed.append(timer)


class Reader:
    def __init__(self):
        self.reads, self.resets, self.closed = 0, 0, False

    def read(self):
        self.reads += 1
        return Load(cpu=float(self.reads))

    def reset(self):
        self.resets += 1

    def close(self):
        self.closed = True


def test_sampler_reads_only_in_a_session():
    node, reader, session = Node(), Reader(), []
    sampler = LoadSampler(node, 1.0, lambda: bool(session), reader)
    (timer,) = node.timers
    assert timer.period == 1.0
    timer.callback()
    assert reader.reads == 0 and sampler.latest is None
    session.append('pad')
    timer.callback()
    timer.callback()
    assert reader.reads == 2 and sampler.latest == Load(cpu=2.0)
    session.clear()
    resets = reader.resets
    timer.callback()
    assert reader.reads == 2 and sampler.latest is None and reader.resets == resets + 1


def test_sampler_period_off_and_back():
    node, reader = Node(), Reader()
    sampler = LoadSampler(node, 1.0, lambda: True, reader)
    node.timers[0].callback()
    assert sampler.latest is not None
    sampler.period(0.0)
    assert node.destroyed == [node.timers[0]] and len(node.timers) == 1
    assert sampler.latest is None
    sampler.period(2.5)
    assert len(node.timers) == 2 and node.timers[1].period == 2.5
    sampler.period(0.5)
    assert node.destroyed == node.timers[:2] and node.timers[2].period == 0.5


def test_sampler_off_from_the_start():
    node = Node()
    sampler = LoadSampler(node, 0.0, lambda: True, Reader())
    assert node.timers == [] and sampler.latest is None


def test_sampler_close():
    reader = Reader()
    sampler = LoadSampler(Node(), 1.0, lambda: True, reader)
    sampler.close()
    assert reader.closed and sampler.latest is None
