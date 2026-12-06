"""The driver contract (A1): topic, type and QoS of cmd_vel, odom and battery."""

from __future__ import annotations

from types import SimpleNamespace

from dharma_health.core.checks.base import Level
from dharma_health.core.checks.driver import (
    BATTERY,
    ODOMETRY,
    TWIST,
    TWIST_STAMPED,
    Contract,
    DriverCheck,
    Endpoint,
    contracts,
)

CMD = Contract('cmd_vel', '/robot/cmd_vel', TWIST, driver_subscribes=True)
ODOM = Contract('odom', '/robot/odom', ODOMETRY, driver_subscribes=False)
MUX = Endpoint('/control_mux_node', TWIST)
DRIVER = Endpoint('/robot/driver', TWIST)


def driver(namespace='robot', cmd_vel='cmd_vel', odom='odom', battery='battery', kind='twist'):
    """Return a stand-in for robot.driver with its topic() rule."""

    def topic(name):
        value = {'cmd_vel': cmd_vel, 'odom': odom, 'battery': battery}[name]
        if not value or value.startswith('/'):
            return value
        return f'/{namespace}/{value}' if namespace else f'/{value}'

    return SimpleNamespace(topic=topic, cmd_vel_type=kind)


def check(*items, grace_until=0.0) -> DriverCheck:
    return DriverCheck(items or (CMD, ODOM), grace_until)


def only(issues):
    assert len(issues) == 1, issues
    return issues[0]


def test_contracts_from_the_robot_driver():
    assert contracts(driver()) == [
        CMD,
        ODOM,
        Contract('battery', '/robot/battery', BATTERY, driver_subscribes=False),
    ]
    stamped = contracts(driver(namespace='', odom='', battery='/bms/state', kind='twist_stamped'))
    assert [(c.name, c.topic, c.type) for c in stamped] == [
        ('cmd_vel', '/cmd_vel', TWIST_STAMPED),
        ('battery', '/bms/state', BATTERY),
    ]


def test_driver_on_its_topics_is_ok():
    c = check()
    c.observe('/robot/cmd_vel', [MUX], [DRIVER])
    c.observe('/robot/odom', [Endpoint('/robot/driver', ODOMETRY)], [])
    issues = c.run(10.0)
    assert [(i.name, i.level) for i in issues] == [
        ('driver:cmd_vel', Level.OK),
        ('driver:odom', Level.OK),
    ]


def test_wrong_topic_is_a_warning_in_the_grace_then_an_error():
    c = check(CMD, grace_until=5.0)
    c.observe('/robot/cmd_vel', [MUX], [])
    c.topics({'/robot/cmd_vel': [TWIST], '/cmd_vel': [TWIST], '/other/cmd': [TWIST]})
    early = only(c.run(1.0))
    assert early.level is Level.WARN and early.name == 'driver:cmd_vel'
    assert 'no driver subscribes /robot/cmd_vel' in early.message
    assert '(found /cmd_vel)' in early.message and '/other/cmd' not in early.message
    assert only(c.run(6.0)).level is Level.ERROR


def test_driver_publishes_nothing_on_odom():
    c = check(ODOM)
    c.observe('/robot/odom', [], [Endpoint('/nav', ODOMETRY)])
    issue = only(c.run(1.0))
    assert issue.level is Level.ERROR and 'no driver publishes /robot/odom' in issue.message


def test_never_observed_is_missing():
    issue = only(check(ODOM, grace_until=5.0).run(1.0))
    assert issue.level is Level.WARN and 'no driver publishes /robot/odom' in issue.message


def test_wrong_type_names_the_node():
    c = check(CMD)
    c.observe('/robot/cmd_vel', [MUX], [Endpoint('/robot/driver', TWIST_STAMPED)])
    issue = only(c.run(1.0))
    assert issue.level is Level.ERROR
    assert issue.message == (
        '/robot/cmd_vel: /robot/driver uses geometry_msgs/msg/TwistStamped, '
        'expected geometry_msgs/msg/Twist'
    )
    assert issue.values == {'topic': '/robot/cmd_vel', 'type': TWIST}


def test_incompatible_reliability_names_both_nodes():
    c = check(ODOM)
    best_effort = Endpoint('/robot/driver', ODOMETRY, reliable=False)
    c.observe('/robot/odom', [best_effort], [Endpoint('/nav', ODOMETRY, reliable=True)])
    issue = only(c.run(1.0))
    assert issue.level is Level.ERROR
    assert issue.message == (
        '/robot/odom: QoS incompatible, /robot/driver publishes best effort, '
        '/nav subscribes reliable'
    )


def test_incompatible_durability():
    c = check(CMD)
    latched = Endpoint('/robot/driver', TWIST, transient_local=True)
    c.observe('/robot/cmd_vel', [MUX], [latched])
    issue = only(c.run(1.0))
    assert 'QoS incompatible, /control_mux_node publishes volatile' in issue.message
    assert '/robot/driver subscribes transient local' in issue.message


def test_compatible_qos_pairs():
    c = check(ODOM)
    pub = Endpoint('/robot/driver', ODOMETRY, reliable=True, transient_local=True)
    c.observe('/robot/odom', [pub], [Endpoint('/nav', ODOMETRY, reliable=False)])
    assert only(c.run(1.0)).level is Level.OK


def test_every_problem_in_one_finding():
    c = check(CMD)
    stamped = Endpoint('/robot/driver', TWIST_STAMPED, transient_local=True)
    c.observe('/robot/cmd_vel', [MUX], [stamped])
    message = only(c.run(1.0)).message
    assert 'uses geometry_msgs/msg/TwistStamped' in message and 'QoS incompatible' in message


def test_a_topic_the_graph_cannot_read_is_named():
    c = check(CMD)
    c.unreadable(CMD.topic, "topic name '/robot/cmd vel' is invalid")
    issue = only(c.run(1.0))
    assert issue.level is Level.ERROR and issue.name == 'driver:cmd_vel'
    assert "cannot read /robot/cmd_vel: topic name '/robot/cmd vel' is invalid" in issue.message
    c.observe(CMD.topic, [], [DRIVER])
    assert only(c.run(1.0)).level is Level.OK
