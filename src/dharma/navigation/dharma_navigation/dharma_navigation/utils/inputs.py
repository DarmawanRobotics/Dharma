"""Subscriptions for node inputs, without QoS event handlers."""

from __future__ import annotations

from functools import partial

from dharma_utils.ros import compat


def quiet_inputs(node, group=None):
    """Return node.create_subscription in group (None: the default) without QoS event handlers."""
    # On Jazzy each event handler makes the multi-threaded executor wake thousands of times a
    # second once a publisher is matched: it holds the GIL and delays TF, timers and services.
    return partial(
        node.create_subscription,
        callback_group=group,
        event_callbacks=compat.no_event_handlers(),
    )
