"""The state's body_height: rounded to mm, about once a second and at once on a move over 1 cm."""

from __future__ import annotations

import math

from dharma_bridge.core.body_height import HeightKeeper
from dharma_bridge.utils.body_height import BodyHeight


def test_the_height_is_rounded_to_a_millimetre():
    keeper = HeightKeeper()
    keeper.take(0.38549)
    assert keeper.view(0.0) == 0.385
    keeper.take(0.2806)
    assert keeper.view(0.1) == 0.281


def test_none_before_a_height_and_bad_values_are_ignored():
    keeper = HeightKeeper()
    assert keeper.view(0.0) is None
    for bad in (math.nan, math.inf, -math.inf, 0.0, -0.1, True, '0.3', None):
        keeper.take(bad)
    assert keeper.view(1.0) is None
    keeper.take(0.385)
    keeper.take(math.nan)
    assert keeper.view(2.0) == 0.385


def test_once_a_second_and_at_once_on_a_move_over_a_centimetre():
    keeper = HeightKeeper()
    keeper.take(0.385)
    assert keeper.view(0.0) == 0.385
    keeper.take(0.394)  # 9 mm: waits for the second
    assert keeper.view(0.1) is None
    assert keeper.view(0.9) is None
    assert keeper.view(1.0) == 0.394
    keeper.take(0.404)  # exactly 1 cm: not more than it
    assert keeper.view(1.1) is None
    keeper.take(0.405)  # 11 mm since the last one sent
    assert keeper.view(1.2) == 0.405
    assert keeper.view(1.3) is None
    keeper.take(0.28)  # sitting down: at once
    assert keeper.view(1.4) == 0.28
    assert keeper.view(2.4) == 0.28  # unchanged, again after a second


class FakeNode:
    """Records what BodyHeight subscribes."""

    def __init__(self):
        self.subscriptions = []

    def create_subscription(self, kind, topic, callback, qos):
        self.subscriptions.append(topic)

    def guarded(self, callback):
        return callback


def test_no_topic_no_subscription_and_no_height():
    node = FakeNode()
    height = BodyHeight(node, '')
    assert node.subscriptions == []
    assert height.view(5.0) is None
    BodyHeight(node, '/s10/height')
    assert node.subscriptions == ['/s10/height']
