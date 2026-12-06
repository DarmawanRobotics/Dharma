"""path_follower_node battery input: a reading outside 0..1 is warned once, with the topic."""

from __future__ import annotations

from sensor_msgs.msg import BatteryState

from dharma_navigation.path_follower_node import PathFollowerNode


def test_battery_in_percent_warns_once_naming_the_topic(ros):
    node = PathFollowerNode()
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
