"""path_follower_node battery input: a reading outside 0..1 is warned once, with the topic."""

from __future__ import annotations

from rclpy.subscription import Subscription
from ros_rig import measured_robot
from sensor_msgs.msg import BatteryState

from dharma_navigation.path_follower_node import PathFollowerNode


def test_battery_in_percent_warns_once_naming_the_topic(ros):
    node = PathFollowerNode(parameter_overrides=measured_robot())
    warnings = []
    node.log.warning = lambda message, **fields: warnings.append((message, fields))
    try:
        node.on_battery(BatteryState(percentage=87.0))
        node.on_battery(BatteryState(percentage=88.0))
        assert len(warnings) == 1
        message, fields = warnings[0]
        assert fields['topic'] == '/battery' and 'battery_scale' in message + str(fields)
        node.on_battery(BatteryState(percentage=0.5))
        assert len(warnings) == 1
    finally:
        node.destroy_node()


def test_battery_warning_names_the_resolved_topic_on_foxy(ros, monkeypatch):
    # Foxy: no Subscription.topic_name and no Node.resolve_topic_name (both Galactic+).
    monkeypatch.delattr(Subscription, 'topic_name')
    node = PathFollowerNode(parameter_overrides=measured_robot())
    warnings = []
    node.log.warning = lambda message, **fields: warnings.append((message, fields))
    node.resolve_topic_name = None  # foxy: ok
    try:
        node.on_battery(BatteryState(percentage=87.0))
        assert len(warnings) == 1 and warnings[0][1]['topic'] == '/battery'
    finally:
        node.destroy_node()
