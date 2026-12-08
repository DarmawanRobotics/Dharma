"""The ingress's own figures: the 10 s line and one line per STOP, in the documented form."""

from __future__ import annotations

import pytest

from dharma_bridge.core.meter import REPORT_SEC, STOP_REPORT_SEC, Meter, percentile

MS = 1_000_000  # ns


class Clock:
    def __init__(self):
        self.ns = 1_000_000 * MS

    def __call__(self) -> int:
        return self.ns


@pytest.mark.parametrize(('q', 'value'), [(0.0, 1), (0.5, 50), (0.95, 95), (0.99, 99), (1.0, 100)])
def test_percentile_is_the_nearest_rank(q, value):
    assert percentile(list(range(100, 0, -1)), q) == value


def test_percentile_of_nothing_is_none():
    assert percentile([], 0.5) is None


def test_the_ingress_line_every_report_period():
    clock = Clock()
    meter = Meter(clock)
    assert meter.report(0.0) == []
    for _ in range(10):  # a stick every 20 ms, published 300 us after the kernel's stamp
        stamp = clock.ns
        meter.arrival(stamp)
        clock.ns += 300_000
        meter.published(stamp)
        meter.batch(1, waited=0.000_040)
        clock.ns = stamp + 20 * MS
    meter.batch(3)  # a timer batch: no lock wait
    assert meter.report(REPORT_SEC - 0.1) == []
    (line,) = meter.report(REPORT_SEC)
    assert line == (
        'ingress n=10 recv_to_publish_us p50=300 p99=300 max=300 '
        'joy_gap_ms p50=20.0 p95=20.0 max=20.0 pauses=0 batch_max=3 lock_wait_us p99=40'
    )
    assert meter.report(2 * REPORT_SEC) == [], 'no datagrams, no line'


def test_a_pause_of_the_sticks_is_counted_not_taken_for_a_gap():
    # the app sends no stick after a STOP, in AUTO or while reconnecting: no late stick
    clock = Clock()
    meter = Meter(clock, pause_sec=0.3)
    stamps = [0, 20, 40, 340, 60_040, 60_060, 60_080]  # ms: 300 is a gap, 60 s a pause
    for stamp in stamps:
        meter.arrival(clock.ns + stamp * MS)
    meter.batch(1)
    meter.report(0.0)
    (line,) = meter.report(REPORT_SEC)
    assert 'joy_gap_ms p50=20.0 p95=300.0 max=300.0 pauses=1 ' in line


def test_unstamped_datagrams_are_counted_without_figures():
    meter = Meter(Clock())
    meter.arrival(None)
    meter.published(None)
    meter.batch(1)
    meter.report(0.0)
    (line,) = meter.report(REPORT_SEC)
    assert line.startswith('ingress n=0 recv_to_publish_us p50=- p99=- max=- joy_gap_ms p50=-')


def test_one_line_per_stop_with_its_copies():
    clock = Clock()
    meter = Meter(clock)
    first = clock.ns
    clock.ns += 800_000
    meter.stop(7, first, 1.0)
    meter.stop(7, first + 5 * MS, 1.005)
    meter.stop(7, first + 10 * MS, 1.010)
    assert meter.report(1.0 + STOP_REPORT_SEC - 0.01) == []
    assert meter.report(1.0 + STOP_REPORT_SEC) == [
        f'estop id=7 recv_ns={first} recv_to_request_us=800 copies=3'
    ]
    meter.stop(7, first + 500 * MS, 1.5)  # a late resend of the same STOP: no second line
    assert meter.report(5.0) == []


def test_a_stop_without_a_stamp():
    meter = Meter(Clock())
    meter.stop(8, None, 0.0)
    assert meter.report(STOP_REPORT_SEC) == ['estop id=8 recv_ns=- recv_to_request_us=- copies=1']
