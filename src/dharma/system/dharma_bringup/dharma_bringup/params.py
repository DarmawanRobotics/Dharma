"""Parameter file mappings (no ROS): dotted names, merging, and node section names."""

from __future__ import annotations

import copy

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
    out: dict = {}
    for section, values in data.items():
        out = merge(out, {node_name(section): values})
    return out


def wildcard_sections(data: dict, keep_bare: bool = False) -> dict:
    """Return data with each bare node section 'x' keyed '/**/x' (and 'x' too if keep_bare)."""
    # rcl matches a bare 'x' to '/x' only. Foxy's rcl skips '/**/x': keep_bare keeps 'x' for a
    # node that reads the file unchanged (wait_still); dharma_utils copies '/**/x' per node (H10).
    out = {}
    for key, section in data.items():
        if key == node_name(key) and '/' not in key:
            out[f'{WILDCARD}/{key}'] = section
            if keep_bare:
                out[key] = copy.deepcopy(section)  # a shared dict would be a YAML alias
        else:
            out[key] = section
    return out
