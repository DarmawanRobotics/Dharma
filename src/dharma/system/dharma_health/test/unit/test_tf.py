"""TF diagnosis (T1-T5): clock offset vs load vs stopped publisher, and the NTP offset."""

from __future__ import annotations

import math

from dharma_health.core.checks.base import Level
from dharma_health.core.checks.clock import ClockCheck, parse_chrony_tracking
from dharma_health.core.checks.tf import TfCheck
from dharma_health.core.config import ClockConfig, DegradationConfig, TfConfig
from dharma_health.core.report import aggregate

CHRONY = """Reference ID    : C0A80001 (gateway)
Stratum         : 3
System time     : 0.000012345 seconds slow of NTP time
Last offset     : +0.000001000 seconds
Leap status     : Normal
"""


def run_edges(ages, step=1.0, parent='camera_init', child='body', config=None):
    """Feed ages (s) sampled every step seconds while the edge keeps updating."""
    tf = TfCheck(config or TfConfig())
    for k, age in enumerate(ages):
        tf.observe(100.0 + k * step, {child: (parent, age)})
    return tf, {i.name: i for i in tf.run(0.0)}


def test_fresh_edge_is_ok():
    _, issues = run_edges([0.02, 0.05, 0.03])
    issue = issues['tf:camera_init->body']
    assert issue.ok and issue.values['age_sec'] == 0.03


def test_steady_late_edge_is_a_clock_offset():
    """T1-T5: 'camera_init->body 1.8 s old' with steady ages points at the source clock."""
    _, issues = run_edges([1.8, 1.85, 1.79, 1.82, 1.8])
    issue = issues['tf:camera_init->body']
    assert issue.level is Level.WARN and issue.values['cause'] == 'clock'
    assert issue.message == 'camera_init->body 1.8 s old, steady (source clock offset?)'


def test_growing_ages_are_load():
    _, issues = run_edges([0.1, 0.6, 1.1, 1.5])
    issue = issues['tf:camera_init->body']
    assert issue.values['cause'] == 'load'
    assert 'varying 0.1-1.5 s (system load?)' in issue.message


def stopped(config=None, parent='camera_init', child='body'):
    """Return a check whose edge was fresh and then is not updated for one second."""
    tf = TfCheck(config or TfConfig())
    tf.observe(100.0, {child: (parent, 0.05)})
    tf.observe(101.0, {child: (parent, 1.05)})  # same stamp, one second later
    return tf


def test_a_required_edge_that_stops_warns_and_then_is_gone():
    tf = stopped(TfConfig(edges=('camera_init->body',)))
    (issue,) = tf.run(0.0)
    assert issue.values['cause'] == 'stopped' and 'not updated' in issue.message
    tf.observe(102.0, {})
    (gone,) = tf.run(0.0)
    assert gone.level is Level.WARN and 'gone' in gone.message


def test_an_optional_edge_that_stops_keeps_the_speed():
    """A tag frame that leaves the camera view ends: no finding for a degradation rule."""
    tf = stopped(parent='camera', child='tag_2')
    assert tf.run(0.0) == []
    assert aggregate(tf.run(0.0), DegradationConfig(rules=('tf:*=0.5',))).speed_scale == 1.0
    tf.observe(102.0, {})  # no longer in TF at all
    assert tf.run(0.0) == []


def test_a_tag_out_of_view_on_the_robot_is_stopped_not_late():
    """Robot 2026-12-09: the age is read a few ms after the sample's clock and the buffer rounds
    the stamp to 1 ms, so an ended tag's stamp seemed to move by a little each sample: it was
    reported 'N s old, varying (system load?)' and held health DEGRADED at speed 0.5."""
    tf = TfCheck(TfConfig())
    stamp = 99.95
    for k, jitter in enumerate((0.0, 0.004, -0.001, 0.007, 0.009, 0.002)):
        t = 100.0 + k
        tf.observe(t, {'tag36h11:0': ('front_camera_optical_frame', t - stamp + jitter)})
    assert tf.run(0.0) == []
    assert aggregate(tf.run(0.0), DegradationConfig(rules=('tf:*=0.5',))).speed_scale == 1.0


def test_an_optional_edge_is_watched_again_when_it_returns():
    tf = stopped(parent='camera', child='tag_2')
    tf.observe(102.0, {'tag_2': ('camera', 0.02)})
    (issue,) = tf.run(0.0)
    assert issue.ok and issue.name == 'tf:camera->tag_2'


def test_future_stamps_and_few_samples():
    _, issues = run_edges([-0.8])
    assert issues['tf:camera_init->body'].values['cause'] == 'clock'
    assert 'in the future' in issues['tf:camera_init->body'].message
    _, issues = run_edges([0.9, 1.4])
    assert issues['tf:camera_init->body'].values['cause'] == 'late'


def test_window_forgets_old_samples():
    tf, _ = run_edges([0.1] * 3 + [1.8] * 4, config=TfConfig(window_sec=3.0))
    (issue,) = tf.run(0.0)
    assert issue.values['cause'] == 'clock'  # the fresh samples left the window


def test_required_edges_and_chain():
    tf = TfCheck(TfConfig(edges=('map->odom',)), chain=('odom', 'base_link'))
    tf.observe(1.0, {'/body': ('/camera_init', 0.01)}, chain_age=math.inf)
    issues = {i.name: i for i in tf.run(0.0)}
    assert issues['tf:map->odom'].message == 'map->odom: no transform'
    assert issues['tf:camera_init->body'].ok  # leading slashes stripped
    assert issues['tf:chain odom->base_link'].level is Level.WARN
    tf.observe(2.0, {'odom': ('map', 0.0)}, chain_age=None)  # chain not checked
    assert 'tf:chain odom->base_link' not in {i.name for i in tf.run(0.0)}


def test_chrony_parsing():
    assert parse_chrony_tracking(CHRONY) == (-0.000012345, True)
    fast = CHRONY.replace('0.000012345 seconds slow', '0.25 seconds fast')
    assert parse_chrony_tracking(fast) == (0.25, True)
    unsynced = CHRONY.replace('Normal', 'Not synchronised')
    assert parse_chrony_tracking(unsynced)[1] is False
    assert parse_chrony_tracking('garbage') == (None, False)


def test_clock_check_runs_the_command_once_per_period():
    calls = []

    def runner(command, timeout):
        calls.append(command)
        return CHRONY.replace('0.000012345 seconds slow', '0.2 seconds fast')

    clock = ClockCheck(ClockConfig(enabled=True, period_sec=10.0), runner)
    issue = clock.run(0.0)[0]
    assert issue.level is Level.WARN and issue.message == 'clock 0.200 s fast of NTP'
    clock.run(5.0)
    assert len(calls) == 1
    clock.run(10.0)
    assert len(calls) == 2


def test_clock_check_failures():
    assert 'failed' in ClockCheck(ClockConfig(), lambda c, t: None).run(0.0)[0].message
    assert 'unreadable' in ClockCheck(ClockConfig(), lambda c, t: 'x').run(0.0)[0].message
    unsynced = CHRONY.replace('Normal', 'Not synchronised')
    issue = ClockCheck(ClockConfig(), lambda c, t: unsynced).run(0.0)[0]
    assert issue.level is Level.WARN and 'not synchronised' in issue.message
    assert ClockCheck(ClockConfig(), lambda c, t: CHRONY).run(0.0)[0].ok


def test_missing_command_fails_cleanly():
    from dharma_health.core.checks.clock import run_command

    assert run_command('/nonexistent/chronyc tracking', 1.0) is None
    assert run_command('', 1.0) is None


def test_a_stale_chain_warns_whatever_edge_stopped():
    """The odometry chain must stay fresh, also when its edges are not listed."""
    tf = TfCheck(TfConfig(), chain=('odom', 'base_link'))
    tf.observe(1.0, {}, chain_age=1.2)
    (issue,) = tf.run(0.0)
    assert issue.level is Level.WARN and issue.message == 'odom->base_link 1.2 s old'
    assert aggregate([issue], DegradationConfig(rules=('tf:*=0.5',))).speed_scale == 0.5
    tf.observe(2.0, {}, chain_age=0.1)
    (issue,) = tf.run(0.0)
    assert issue.ok
