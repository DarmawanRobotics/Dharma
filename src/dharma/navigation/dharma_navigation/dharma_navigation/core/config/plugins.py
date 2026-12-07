"""The <name>.* sections of plugins: path controllers, avoidance modes, avoidance policies."""

from __future__ import annotations

from dataclasses import fields

from dharma_utils.plugins import Registry


def plugin_sections(registry: Registry, owner: type) -> list[tuple[str, type]]:
    """Return (name, Config) of every plugin whose name is not a section of owner already."""
    # a built-in section (the follower's path_shift.*, the policies of AvoidanceConfig) is the
    # node's own: declaring it again as <name>.* would clash
    taken = {f.name for f in fields(owner)}
    return [(name, registry.get(name).Config) for name in registry.names() if name not in taken]
