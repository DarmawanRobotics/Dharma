"""Stale odometry (owner, 2026-12-06): silent past 0.5 s warns, past 2.0 s stops."""

from __future__ import annotations

import pytest

from dharma_health.core.checks.base import Level
from dharma_health.core.checks.odometry import (
    OdometryCheck,
    UnwatchedOdometryCheck,
    odometry_topic,
)
from dharma_health.core.config import HealthConfig, OdometryConfig
from dharma_utils.config import ConfigError, build
from dharma_utils.robot.profile import OdometrySource

TOPIC = '/robot/odom'


def make(grace_until: float = 0.0, **kwargs) -> OdometryCheck:
    return OdometryCheck(OdometryConfig(**kwargs), TOPIC, grace_until)


def test_defaults_follow_the_owner_decision():
    config = OdometryConfig()
    assert (config.stale_warn_sec, config.stale_error_sec) == (0.5, 2.0)


def test_silent_beyond_warn_then_error_then_recovery_clears():
    check = make()
    check.on_odometry(10.0)
    [fresh] = check.run(10.4)
    assert fresh.level is Level.OK and fresh.name == f'odometry:{TOPIC}'
    [warn] = check.run(10.6)
    assert warn.level is Level.WARN
    assert warn.message == f'{TOPIC} silent for 0.6 s'
    assert warn.values['age_sec'] == pytest.approx(0.6)
    [error] = check.run(12.1)
    assert error.level is Level.ERROR
    assert error.message == f'{TOPIC} silent for 2.1 s (robot holds)'
    check.on_odometry(12.2)
    [ok] = check.run(12.3)
    assert ok.level is Level.OK


def test_never_received_warns_in_the_grace_then_errors():
    check = make(grace_until=5.0)
    [early] = check.run(1.0)
    assert early.level is Level.WARN and early.message == f'no {TOPIC} received'
    [late] = check.run(5.1)
    assert late.level is Level.ERROR


def test_live_limits():
    check = make()
    check.on_odometry(0.0)
    check.configure(OdometryConfig(stale_warn_sec=1.0, stale_error_sec=3.0))
    assert check.run(0.8)[0].level is Level.OK
    assert check.run(2.5)[0].level is Level.WARN


def test_warn_limit_below_error_limit():
    assert OdometryConfig(stale_warn_sec=2.0, stale_error_sec=1.0).validate()
    with pytest.raises(ConfigError):
        build(HealthConfig, {'odometry.stale_warn_sec': 3.0})


def test_topic_precedence():
    assert odometry_topic('/lio/odom', '', '/robot/odom') == '/lio/odom'
    assert odometry_topic('', '', '/robot/odom') == '/robot/odom'  # the estimator's, else driver's
    assert odometry_topic('/lio/odom', '/x/odom', '/robot/odom') == '/x/odom'  # the override
    assert odometry_topic('', '', '') == ''


def test_an_unwatched_odometry_is_a_standing_warning_that_keeps_the_speed():
    unwatched = OdometrySource(watch=False, topic='/lio/odom')
    (issue,) = UnwatchedOdometryCheck(unwatched).run(0.0)
    assert (issue.level, issue.name, issue.advisory) == (Level.WARN, 'odometry:unwatched', True)
    assert 'robot.odometry.watch is false' in issue.message
    assert 'world_frame, body_frame, rate_hz empty' in issue.message
    assert 'topic' not in issue.message.split('(')[1]
