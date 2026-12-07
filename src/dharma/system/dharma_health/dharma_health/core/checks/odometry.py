"""One odometry topic (by default the driver's): silent too long warns, then stops the robot."""

from __future__ import annotations

from dharma_health.core.checks.base import Check, Issue, Level, fmt
from dharma_health.core.config import OdometryConfig


def odometry_topic(source: str, override: str, driver: str) -> str:
    """Return the watched topic: the override, else robot.odometry.topic, else the driver's."""
    return override or source or driver


class OdometryCheck(Check):
    """One finding: the time since the last odometry message arrived."""

    def __init__(self, config: OdometryConfig, topic: str, grace_until: float):
        self.config = config
        self.topic = topic
        self.grace_until = grace_until
        self.received: float | None = None

    def configure(self, config: OdometryConfig):
        """Apply live limit changes."""
        self.config = config

    def on_odometry(self, now: float):
        """Store the arrival of a message at monotonic now."""
        self.received = now

    def run(self, now: float) -> list[Issue]:
        """Return the finding of the odometry topic."""
        name = f'odometry:{self.topic}'
        if self.received is None:
            level = Level.WARN if now < self.grace_until else Level.ERROR
            return [Issue(level, name, f'no {self.topic} received')]
        age = now - self.received
        values = {'age_sec': age}
        text = f'{self.topic} silent for {fmt(age)} s'
        if age > self.config.stale_error_sec:
            return [Issue(Level.ERROR, name, f'{text} (robot holds)', values)]
        if age > self.config.stale_warn_sec:
            return [Issue(Level.WARN, name, text, values)]
        return [Issue(Level.OK, name, f'{self.topic} {fmt(age, 2)} s', values)]


class UnwatchedOdometryCheck(Check):
    """A standing warning while the robot file opts out of the odometry watch (watch: false)."""

    NAME = 'odometry:unwatched'

    def __init__(self, odometry):
        self.message = unwatched_message(odometry)

    def run(self, now: float) -> list[Issue]:
        """Return the warning; advisory: an explicit opt-out never lowers the speed."""
        return [Issue(Level.WARN, self.NAME, self.message, advisory=True)]


def unwatched_message(odometry) -> str:
    """Return what robot.odometry (watch: false) leaves unwatched."""
    names = ('topic', 'world_frame', 'body_frame') if odometry.mode == 'bridge' else ('topic',)
    empty = [n for n in names if not getattr(odometry, n)]
    if odometry.rate_hz <= 0.0:
        empty.append('rate_hz')
    gaps = f' ({", ".join(empty)} empty)' if empty else ''
    return f'robot.odometry.watch is false: the odometry runs unwatched{gaps}'
