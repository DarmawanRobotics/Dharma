"""Name handling that works on every distro: topic resolution and the global TF topics."""

from __future__ import annotations

from typing import Callable

GLOBAL_TF = {'tf_sub': '/tf', 'tf_static_sub': '/tf_static'}


def topic_resolver(node) -> Callable[[str], str]:
    """Return a function giving the fully qualified name of a topic as node sees it."""
    resolve = getattr(node, 'resolve_topic_name', None)  # foxy: ok (Galactic+: expand + remap)
    if resolve is not None:
        return resolve
    from rclpy.expand_topic_name import expand_topic_name

    # Foxy: expansion only (~, relative names); remapping rules are not applied
    return lambda topic: expand_topic_name(topic, node.get_name(), node.get_namespace())


def listen_to_global_tf(node, listener) -> list[str]:
    """
    Move a TransformListener's subscriptions to /tf and /tf_static; return what was moved.

    Foxy's listener subscribes to the relative names 'tf' / 'tf_static', so a namespaced node
    hears /<ns>/tf instead of the /tf every broadcaster publishes (Galactic+ use /tf already).
    """
    moved = []
    for attribute, topic in GLOBAL_TF.items():
        old = getattr(listener, attribute, None)
        if old is None or old.topic_name == topic:
            continue
        new = node.create_subscription(
            old.msg_type, topic, old.callback, old.qos_profile, callback_group=old.callback_group
        )
        node.destroy_subscription(old)
        setattr(listener, attribute, new)
        moved.append(topic)
    return moved
