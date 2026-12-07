"""Parameter file mappings (no ROS): dotted names, merging, and node section names."""

from __future__ import annotations

WILDCARD = '/**'


def flatten(values: dict, prefix: str = '') -> dict:
    """Return nested parameters as dotted names: {'a': {'b': 1}} -> {'a.b': 1}."""
    flat = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            flat.update(flatten(value, f'{name}.'))
        else:
            flat[name] = value
    return flat


def nested(values: dict) -> dict:
    """Return parameters with dotted names as mappings, in order: {'a.b': 1} -> {'a': {'b': 1}}."""
    out: dict = {}
    for key, value in values.items():
        parts = key.split('.') if isinstance(key, str) else [key]
        entry = nested(value) if isinstance(value, dict) else value
        for part in reversed(parts[1:]):
            entry = {part: entry}
        out = merge(out, {parts[0]: entry})
    return out


def merge(base: dict, extra: dict) -> dict:
    """Return base with extra merged in, recursively; extra wins (lists are replaced)."""
    out = dict(base)
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = merge(out[key], value)
        else:
            out[key] = value
    return out


def node_name(section: str) -> str:
    """Return the node of a section: '/**/x' and '/x' are 'x'; '/**' and namespaced keys stay."""
    name = section[len(WILDCARD) + 1 :] if section.startswith(f'{WILDCARD}/') else section
    bare = name.lstrip('/')
    return bare if bare and '/' not in bare and '*' not in bare else section


def node_sections(data: dict) -> dict:
    """Return a parameter file with '/**/x', '/x' and 'x' merged into one section 'x', in order."""
    # rcl reads 'a.b' and 'a: {b}' as one parameter: nest both, so it is written once.
    out: dict = {}
    for section, values in data.items():
        own = values.get('ros__parameters') if isinstance(values, dict) else None
        own = own if isinstance(own, dict) else None
        section_values = {**values, 'ros__parameters': nested(own)} if own else values
        out = merge(out, {node_name(section): section_values})
    return out


def wildcard_sections(data: dict) -> dict:
    """Return data with each bare node section 'x' keyed '/**/x' (rcl matches 'x' to '/x' only)."""
    out = {}
    for key, section in data.items():
        out[f'{WILDCARD}/{key}' if key == node_name(key) and '/' not in key else key] = section
    return out
