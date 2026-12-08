"""SENSOR_LATEST: only the newest sample waits for a late reader, from any kind of publisher."""

from __future__ import annotations

import time

import pytest
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from std_msgs.msg import String

from dharma_utils.ros import COMMAND, LATCHED, SENSOR, SENSOR_LATEST, DharmaNode, compat
from dharma_utils.testing import Collector, wait_for


@pytest.fixture
def ros():
    compat.init()
    yield
    compat.try_shutdown()


def test_sensor_latest_is_best_effort_and_one_deep():
    assert SENSOR_LATEST.depth == 1
    assert SENSOR_LATEST.history == QoSHistoryPolicy.KEEP_LAST
    assert SENSOR_LATEST.reliability == QoSReliabilityPolicy.BEST_EFFORT
    assert SENSOR_LATEST.durability == QoSDurabilityPolicy.VOLATILE
    assert SENSOR.depth > 1  # what the clouds and scans were read with before


def spin_for(executor, seconds: float):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.01)


@pytest.mark.parametrize(
    'publisher_qos',
    [COMMAND, SENSOR, LATCHED, 10],
    ids=['reliable', 'best_effort', 'latched', 'depth_10'],
)
def test_a_late_reader_gets_only_the_newest_of_every_publisher(ros, publisher_qos):
    """Five messages while the reader does not spin: it then takes the last one only."""
    node = DharmaNode('qos_latest_reader')
    sender = DharmaNode('qos_latest_sender')
    received = Collector(node, String, 'qos/latest', SENSOR_LATEST)
    pub = sender.create_publisher(String, 'qos/latest', publisher_qos)
    executor = compat.make_executor(1)
    executor.add_node(node)
    try:
        assert wait_for(lambda: pub.get_subscription_count() == 1, 5.0), 'QoS incompatible'
        for k in range(5):
            pub.publish(String(data=f'scan {k}'))
        time.sleep(0.5)  # all five reached the reader, whose history keeps the newest
        spin_for(executor, 0.5)
        assert [m.data for m in received.messages] == ['scan 4']
    finally:
        compat.stop_executor(executor, 1.0)
        node.destroy_node()
        sender.destroy_node()
