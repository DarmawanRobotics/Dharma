"""ROS 2 parameter files as layers of dotted values per node."""

from __future__ import annotations

from dataclasses import dataclass
import os
from typing import Any

import yaml

WILDCARD = '*'


class ParamsError(ValueError):
    """A parameter file is unreadable or not a node -> ros__parameters mapping."""


@dataclass(frozen=True)
class Layer:
    """One parameter file: node -> dotted name -> value (WILDCARD for /**)."""

    label: str
    path: str
    params: dict[str, dict[str, Any]]


def node_key(name: str) -> str:
    """Return the section name as the console keys it: no slash or /**/ prefix, /** as WILDCARD."""
    name = str(name).strip()
    if name in ('/**', '**'):
        return WILDCARD
    name = name.lstrip('/')
    return name[3:] if name.startswith('**/') else name


def flatten(values: dict, prefix: str = '') -> dict[str, Any]:
    """Return nested parameters as dotted names: {'a': {'b': 1}} -> {'a.b': 1}."""
    flat = {}
    for key, value in values.items():
        name = f'{prefix}{key}'
        if isinstance(value, dict):
            flat.update(flatten(value, f'{name}.'))
        else:
            flat[name] = value
    return flat


def parse_params(data: Any, source: str = '') -> dict[str, dict[str, Any]]:
    """Return node -> dotted values of a parsed parameter file."""
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ParamsError(f'{source}: expected a mapping of node names')
    out: dict[str, dict[str, Any]] = {}
    for name, section in data.items():
        params = section.get('ros__parameters') if isinstance(section, dict) else None
        if not isinstance(params, dict):
            raise ParamsError(f'{source}: "{name}" needs a ros__parameters mapping')
        out.setdefault(node_key(name), {}).update(flatten(params))
    return out


def read_layer(path: str, label: str = '') -> Layer:
    """Read a parameter file; a missing file is an empty layer."""
    label = label or os.path.basename(path)
    if not os.path.exists(path):
        return Layer(label, path, {})
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as error:
        raise ParamsError(f'{path}: {error}') from error
    return Layer(label, path, parse_params(data, path))


class Layers:
    """Read-only layers, lowest first: package defaults, product files."""

    def __init__(self, layers: list[Layer]):
        self.layers = list(layers)

    def lookup(self, node: str, name: str) -> tuple[Any, str] | None:
        """Return (value, layer label) of the highest layer setting it, or None."""
        for layer in reversed(self.layers):
            for section in (node, WILDCARD):
                values = layer.params.get(section, {})
                if name in values:
                    return values[name], layer.label
        return None

    def values(self, node: str, name: str) -> list[tuple[str, Any]]:
        """Return (label, value) of every layer that sets it, lowest first."""
        out = []
        for layer in self.layers:
            for section in (WILDCARD, node):
                values = layer.params.get(section, {})
                if name in values:
                    out.append((layer.label, values[name]))
        return out

    def names(self, node: str) -> set[str]:
        """Return every parameter name set for the node itself in some layer."""
        return {n for layer in self.layers for n in layer.params.get(node, {})}

    def nodes(self) -> set[str]:
        """Return every node with a section in some layer."""
        return {n for layer in self.layers for n in layer.params if n != WILDCARD}
