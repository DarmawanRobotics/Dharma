"""The driver contract (robot.driver): the driver on its topics, with their types and QoS."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_health.core.checks.base import Check, Issue, Level

TWIST = 'geometry_msgs/msg/Twist'
TWIST_STAMPED = 'geometry_msgs/msg/TwistStamped'
ODOMETRY = 'nav_msgs/msg/Odometry'
BATTERY = 'sensor_msgs/msg/BatteryState'
CMD_VEL_TYPES = {'twist': TWIST, 'twist_stamped': TWIST_STAMPED}


@dataclass(frozen=True)
class Contract:
    """One driver topic: absolute name, message type, which side the driver is on."""

    name: str
    topic: str
    type: str
    driver_subscribes: bool


@dataclass(frozen=True)
class Endpoint:
    """A publisher or subscription of a topic as the ROS graph reports it."""

    node: str
    type: str
    reliable: bool = True
    transient_local: bool = False


def contracts(driver) -> list[Contract]:
    """Return the contracts of robot.driver; an empty topic is not part of the robot."""
    items = [
        Contract('cmd_vel', driver.topic('cmd_vel'), CMD_VEL_TYPES[driver.cmd_vel_type], True),
        Contract('odom', driver.topic('odom'), ODOMETRY, False),
        Contract('battery', driver.topic('battery'), BATTERY, False),
    ]
    return [c for c in items if c.topic]


def qos_problem(pub: Endpoint, sub: Endpoint) -> str | None:
    """Return why a publisher cannot serve a subscription, None when they match."""
    if sub.reliable and not pub.reliable:
        return f'{pub.node} publishes best effort, {sub.node} subscribes reliable'
    if sub.transient_local and not pub.transient_local:
        return f'{pub.node} publishes volatile, {sub.node} subscribes transient local'
    return None


def leaf(topic: str) -> str:
    """Return the last segment of a topic name."""
    return topic.rsplit('/', 1)[-1]


class DriverCheck(Check):
    """One finding per driver topic; a broken contract is an error after the start-up grace."""

    def __init__(self, items, grace_until: float):
        self.items = list(items)
        self.grace_until = grace_until
        self.endpoints: dict[str, tuple[list[Endpoint], list[Endpoint]]] = {}
        self.known: dict[str, list[str]] = {}
        self.errors: dict[str, str] = {}

    def observe(self, topic: str, publishers, subscriptions):
        """Store the endpoints of a driver topic (get_*_info_by_topic)."""
        self.endpoints[topic] = (list(publishers), list(subscriptions))
        self.errors.pop(topic, None)

    def unreadable(self, topic: str, reason: str):
        """Record that the graph could not be asked about a topic, e.g. an invalid name."""
        self.endpoints.pop(topic, None)
        self.errors[topic] = reason

    def topics(self, names_and_types: dict):
        """Store every topic of the graph, to name a likely intended one."""
        self.known = dict(names_and_types)

    def run(self, now: float) -> list[Issue]:
        """Return one finding per driver topic."""
        failed = Level.WARN if now < self.grace_until else Level.ERROR
        findings = []
        for item in self.items:
            problems = self._problems(item)
            values = {'topic': item.topic, 'type': item.type}
            key = f'driver:{item.name}'
            if problems:
                findings.append(Issue(failed, key, '; '.join(problems), values))
            else:
                findings.append(Issue(Level.OK, key, f'{item.topic} ok', values))
        return findings

    def _problems(self, item: Contract) -> list[str]:
        if item.topic in self.errors:
            return [f'cannot read {item.topic}: {self.errors[item.topic]}']
        publishers, subscriptions = self.endpoints.get(item.topic, ([], []))
        driver = subscriptions if item.driver_subscribes else publishers
        problems = []
        if not driver:
            verb = 'subscribes' if item.driver_subscribes else 'publishes'
            problems.append(f'no driver {verb} {item.topic}{self._hint(item)}')
        problems += [
            f'{item.topic}: {e.node} uses {e.type}, expected {item.type}'
            for e in publishers + subscriptions
            if e.type != item.type
        ]
        for pub in publishers:
            for sub in subscriptions:
                problem = qos_problem(pub, sub)
                if problem:
                    problems.append(f'{item.topic}: QoS incompatible, {problem}')
        return problems

    def _hint(self, item: Contract) -> str:
        found = sorted(t for t in self.known if t != item.topic and leaf(t) == leaf(item.topic))
        return f' (found {", ".join(found)})' if found else ''
