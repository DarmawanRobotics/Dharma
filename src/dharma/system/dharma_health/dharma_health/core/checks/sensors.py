"""Sensor topics: message rate AND header stamp age (a 10 Hz topic with 2 s old stamps is late)."""

from __future__ import annotations

from dataclasses import replace

from dharma_health.core.checks.base import Check, Issue, Level, fmt
from dharma_health.core.config import DegradationConfig, SensorsConfig
from dharma_health.core.report import issue_scale
from dharma_health.core.specs import TopicSpec, parse_relays, parse_rules, parse_topics
from dharma_utils.math import RateMeter

NONE_WATCHED = 'no sensor watched: set sensors.topics or use the Dharma bringup'
NONE_GUARDED = (
    'no sensor watched for speed: no watched topic has a sensor:<topic> rule below 1 in '
    'degradation.rules, so a dead LiDAR keeps full speed'
)


class TopicMonitor:
    """Arrivals of one topic and the stamp age of its newest message."""

    def __init__(self, spec: TopicSpec, window_sec: float):
        self.spec = spec
        self.meter = RateMeter(window_sec)
        self.subscribed = False
        self.published: bool | None = None  # a relayed topic has a publisher (None: not asked)
        self.note = ''
        self.age_sec: float | None = None

    def on_message(self, now: float, age_sec: float | None):
        """Record an arrival at monotonic now; age_sec: clock now - header stamp (None: none)."""
        self.meter.tick(now)
        if age_sec is not None:
            self.age_sec = age_sec


class SensorCheck(Check):
    """One finding per configured topic: published, fast enough, stamps neither old nor ahead."""

    def __init__(self, config: SensorsConfig, resolve=None, degradation=None):
        """resolve: topic -> fully qualified name (the node's namespace), identity by default."""
        self.config = config
        self.degradation = degradation or DegradationConfig()
        resolve = resolve or (lambda topic: topic)
        specs = [replace(s, topic=resolve(s.topic)) for s in parse_topics(config.topics)]
        self.topics = {s.topic: TopicMonitor(s, config.window_sec) for s in specs}
        relays: dict = {}
        for topic, relay in parse_relays(config.relays).items():  # the first entry of a topic
            relays.setdefault(resolve(topic), resolve(relay))
        # a relay repeats the headers of a heavy topic (a LiDAR cloud) that is then never taken
        self.relays = {t: r for t, r in relays.items() if t in self.topics and r != t}
        self.stray = sorted(t for t in relays if t not in self.topics)  # relays of no entry

    def configure(self, config: SensorsConfig, degradation: DegradationConfig | None = None):
        """Apply live changes (thresholds and rules; the topic list is fixed at start)."""
        self.config = config
        self.degradation = degradation or self.degradation

    def unwatched(self) -> str:
        """Return why no watched topic lowers the speed when late ('' when one does)."""
        if not self.topics:
            return NONE_WATCHED
        rules = parse_rules(self.degradation.rules)
        warn = self.degradation.warn_scale
        late = [Issue(Level.WARN, f'sensor:{topic}', '') for topic in self.topics]
        return '' if any(issue_scale(i, rules, warn) < 1.0 for i in late) else NONE_GUARDED

    def source(self, topic: str) -> str:
        """Return the topic to subscribe for a watched topic: its relay, else itself."""
        return self.relays.get(topic, topic)

    def subscribed(self, topic: str):
        """Mark a topic as subscribed (it is published)."""
        self.topics[topic].subscribed = True

    def published(self, topic: str, has_publisher: bool):
        """Record whether a relayed topic itself has a publisher (asked of the graph)."""
        self.topics[topic].published = has_publisher

    def unavailable(self, topic: str, note: str):
        """Say why a published topic cannot be subscribed (e.g. its type is not installed)."""
        self.topics[topic].note = note

    def on_message(self, topic: str, now: float, age_sec: float | None = None):
        """Record a message of topic at monotonic now."""
        self.topics[topic].on_message(now, age_sec)

    def run(self, now: float) -> list[Issue]:
        """Return one finding per topic, and sensor:none when no topic lowers the speed."""
        findings = [self._check(m, now) for m in self.topics.values()]
        reason = self.unwatched()
        none = Issue(Level.WARN, 'sensor:none', reason, advisory=True)  # never slows down
        return [*findings, none] if reason else findings

    def _check(self, monitor: TopicMonitor, now: float) -> Issue:
        spec = monitor.spec
        name = f'sensor:{spec.topic}'
        relay = self.relays.get(spec.topic)
        via = {'via': relay} if relay else {}
        if not monitor.subscribed:
            text = f'{spec.topic} {unseen(monitor, relay)}'
            return Issue(Level.WARN, name, text, {'min_hz': spec.min_hz, **via})
        hz = monitor.meter.rate(now)
        values = {'hz': hz, 'min_hz': spec.min_hz, **via}
        problems = []
        if hz < spec.min_hz * self.config.rate_tolerance:
            if relay and monitor.published is False:  # the relay's own publisher is no sensor
                return Issue(Level.WARN, name, f'{spec.topic} not published', values)
            on = f' on {relay}' if relay else ''  # measured on the relay, not on the topic
            problems.append(f'{fmt(hz)} Hz{on} (min {fmt(spec.min_hz)})')
        if monitor.age_sec is not None:
            values['age_sec'] = monitor.age_sec
            problems += self._age_problems(spec, monitor.age_sec)
        if problems:
            return Issue(Level.WARN, name, f'{spec.topic} {", ".join(problems)}', values)
        return Issue(Level.OK, name, f'{spec.topic} {fmt(hz)} Hz', values)

    def _age_problems(self, spec: TopicSpec, age: float) -> list[str]:
        limit = self.config.max_age_sec if spec.max_age_sec is None else spec.max_age_sec
        if limit <= 0.0:
            return []
        if age < -self.config.max_future_sec:
            return [f'stamps {fmt(-age, 2)} s in the future (clock offset?)']
        if age > limit:
            return [f'stamps {fmt(age, 2)} s old (max {fmt(limit, 2)})']
        return []


def unseen(monitor: TopicMonitor, relay: str | None) -> str:
    """Return why a watched topic is not subscribed: its type, its relay or no publisher."""
    if monitor.note:
        return f'not subscribed: {monitor.note}'
    if relay and monitor.published is not False:
        return f'not seen: {relay} not published'
    return 'not published'
