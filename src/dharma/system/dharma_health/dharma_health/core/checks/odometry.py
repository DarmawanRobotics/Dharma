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
    """A standing warning while robot.odometry.watch is false and health watches no odometry."""

    NAME = 'odometry:unwatched'

    def __init__(self, gaps: list[str]):
        self.message = (
            f'robot.odometry.watch is false: the odometry runs unwatched ({"; ".join(gaps)})'
        )

    def run(self, now: float) -> list[Issue]:
        """Return the warning; advisory: an explicit opt-out never lowers the speed."""
        return [Issue(Level.WARN, self.NAME, self.message, advisory=True)]


def unwatched_gaps(topic: str, rate_hz: float) -> list[str]:
    """Return why health watches no odometry: no topic (after the fallbacks) or no rate."""
    gaps = [] if topic else ['no odometry topic']
    return gaps + (['robot.odometry.rate_hz 0: no rate rule'] if rate_hz <= 0.0 else [])
