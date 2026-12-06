"""The site parameter file edited in place: comments, order and quoting are kept."""

from __future__ import annotations

import io
from typing import Any

from ruamel.yaml import YAML
from ruamel.yaml.comments import CommentedMap, CommentedSeq

from dharma_console.core.params import node_key, section_name

PARAMS = 'ros__parameters'


def _yaml() -> YAML:
    yaml = YAML()
    yaml.preserve_quotes = True
    yaml.width = 4096
    yaml.indent(mapping=2, sequence=4, offset=2)
    return yaml


class SiteFile:
    """A ROS 2 parameter file whose values are set and removed by dotted name."""

    def __init__(self, text: str = '', namespace: str = '', wildcard: bool = True):
        data = _yaml().load(text) if text.strip() else None
        self.data = data if isinstance(data, CommentedMap) else CommentedMap()
        self.namespace = namespace
        self.wildcard = wildcard

    def set(self, node: str, name: str, value: Any) -> None:
        """Set a parameter, keeping the file's nested or dotted style."""
        params = self._params(node, create=True)
        chain = _find(params, name.split('.'))
        if chain:
            parent, key = chain[-1]
            parent[key] = _node_value(value)
            return
        _insert(params, name.split('.'), _node_value(value))

    def remove(self, node: str, name: str) -> bool:
        """Remove a parameter and the sections it leaves empty; return False if absent."""
        params = self._params(node, create=False)
        chain = _find(params, name.split('.')) if params is not None else None
        if not chain:
            return False
        for parent, key in reversed(chain):
            del parent[key]
            if parent:
                break
        if not params:
            del self.data[self._section_key(node)]
        return True

    def text(self) -> str:
        """Return the file content."""
        if not self.data:
            return ''
        stream = io.StringIO()
        _yaml().dump(self.data, stream)
        return stream.getvalue()

    def _section_key(self, node: str):
        # A node name without a leading '/' is already the node, as node_key returns it.
        ns, wild = self.namespace, self.wildcard
        node = node_key(node, ns, wild) if node.startswith('/') else node
        return next((k for k in self.data if node_key(k, ns, wild) == node), None)

    def _params(self, node: str, create: bool) -> CommentedMap | None:
        key = self._section_key(node)
        if key is None:
            if not create:
                return None
            key = section_name(node, self.namespace, self.wildcard)
            self.data[key] = CommentedMap()
        section = self.data[key]
        if not isinstance(section, dict):
            raise ValueError(f'"{key}" is not a mapping')
        if PARAMS not in section:
            if not create:
                return None
            section[PARAMS] = CommentedMap()
        return section[PARAMS]


def _find(mapping: dict, parts: list[str]) -> list[tuple[dict, str]] | None:
    """Return the (map, key) chain to a dotted name, nested or dotted keys alike."""
    for i in range(len(parts), 0, -1):
        key = '.'.join(parts[:i])
        if key not in mapping:
            continue
        if i == len(parts):
            return [(mapping, key)]
        if isinstance(mapping[key], dict):
            rest = _find(mapping[key], parts[i:])
            if rest:
                return [(mapping, key), *rest]
    return None


def _insert(mapping: dict, parts: list[str], value: Any) -> None:
    """Add a dotted name: into existing sections, dotted where the siblings are dotted."""
    head = parts[0]
    if len(parts) == 1:
        mapping[head] = value
    elif isinstance(mapping.get(head), dict):
        _insert(mapping[head], parts[1:], value)
    elif any(str(k).startswith(f'{head}.') for k in mapping):
        mapping['.'.join(parts)] = value
    else:
        mapping[head] = CommentedMap()
        _insert(mapping[head], parts[1:], value)


def _node_value(value: Any) -> Any:
    if isinstance(value, (list, tuple)):
        seq = CommentedSeq(value)
        seq.fa.set_flow_style()
        return seq
    return value
