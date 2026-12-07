"""Parameter values in layers, the site file's values and the pending edits."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from dharma_console.core.options import Option, options_for, raw_option, validate
from dharma_console.core.params import WILDCARD, Layers
from dharma_console.core.registry import Registry
from dharma_utils.config import ConfigError, build

REMOVE = object()


@dataclass(frozen=True)
class Change:
    """One pending edit of the site file: a new value, or the site value removed."""

    option: Option
    old: Any
    new: Any
    remove: bool


class ConfigStore:
    """Every node's options with their inherited, site and pending values."""

    def __init__(self, registry: Registry, layers: Layers, site: dict, hide=()):
        self.registry = registry
        self.layers = layers
        self.site = {node: dict(values) for node, values in site.items()}
        self.pending: dict[str, Any] = {}
        hidden = set(hide)
        self.nodes: dict[str, list[Option]] = {}
        for name, spec in registry.nodes.items():
            if name not in hidden:
                self.nodes[name] = options_for(spec)
        for name in sorted((layers.nodes() | set(self.site)) - hidden - {WILDCARD}):
            self._add_raw(name)

    def _add_raw(self, node: str):
        options = self.nodes.setdefault(node, [])
        known = {o.name for o in options}
        values = {n: v for n, v in self._file_values(node).items() if n not in known}
        options += [raw_option(node, n, v) for n, v in sorted(values.items())]

    def _file_values(self, node: str) -> dict[str, Any]:
        values = {n: self.layers.lookup(node, n)[0] for n in self.layers.names(node)}
        values.update(self.site.get(node, {}))
        return values

    def inherited(self, option: Option) -> tuple[Any, str]:
        """Return the value without the site file, and where it comes from."""
        found = self.layers.lookup(option.node, option.name)
        return found if found is not None else (option.default, 'default')

    def in_site(self, option: Option) -> bool:
        """Return True when the site file sets the option."""
        return option.name in self.site.get(option.node, {})

    def value(self, option: Option) -> Any:
        """Return the value in use after saving: pending, site or inherited."""
        pending = self.pending.get(option.key, None)
        if pending is REMOVE:
            return self.inherited(option)[0]
        if option.key in self.pending:
            return pending
        if self.in_site(option):
            return self.site[option.node][option.name]
        return self.inherited(option)[0]

    def source(self, option: Option) -> str:
        """Return 'changed', 'site' or the label of the layer the value comes from."""
        if option.key in self.pending:
            return 'changed'
        return 'site' if self.in_site(option) else self.inherited(option)[1]

    def set(self, option: Option, value: Any) -> str | None:
        """Schedule a new value; return a problem instead when it is invalid."""
        value, problem = validate(option, value)
        if problem:
            return problem
        if _same(value, self.inherited(option)[0]):
            return self.reset(option)
        if self.in_site(option) and _same(value, self.site[option.node][option.name]):
            self.pending.pop(option.key, None)
        else:
            self.pending[option.key] = value
        return None

    def reset(self, option: Option) -> None:
        """Schedule removing the site value (back to the inherited one)."""
        if self.in_site(option):
            self.pending[option.key] = REMOVE
        else:
            self.pending.pop(option.key, None)

    def option(self, key: str) -> Option | None:
        """Return the option with a node:name key."""
        node = key.split(':', 1)[0]
        return next((o for o in self.nodes.get(node, ()) if o.key == key), None)

    def changes(self) -> list[Change]:
        """Return the pending edits, sorted by node and name."""
        out = []
        for key in sorted(self.pending):
            option = self.option(key)
            if option is None:
                continue
            old = self.site[option.node][option.name] if self.in_site(option) else None
            new = self.pending[key]
            remove = new is REMOVE
            out.append(Change(option, old, None if remove else new, remove))
        return out

    def problems(self) -> list[str]:
        """Return the cross-field problems the pending edits add to a node.

        A problem the saved values already have is not the edit's: a value the launch derives
        (for example perception's input from the robot file) is empty in the files the console
        reads, and must not block every edit of that node.
        """
        problems = []
        changed = {c.option.node for c in self.changes()}
        for node in sorted(changed & set(self.registry.nodes)):
            options = self.nodes[node]
            after = self._node_problems(node, {o.name: self.value(o) for o in options})
            before = set(self._node_problems(node, {o.name: self.saved(o) for o in options}))
            problems += [f'{node}: {p}' for p in after if p not in before]
        return problems

    def saved(self, option: Option) -> Any:
        """Return the value in use before the pending edits: site or inherited."""
        if self.in_site(option):
            return self.site[option.node][option.name]
        return self.inherited(option)[0]

    def _node_problems(self, node: str, values: dict) -> list[str]:
        problems = []
        for cls, prefix in self.registry.nodes[node].configs:
            try:
                build(cls, values, prefix)
            except ConfigError as error:
                problems += list(error.problems)
        return problems

    def commit(self) -> None:
        """Apply the pending edits to the site values (after the file was written)."""
        for change in self.changes():
            values = self.site.setdefault(change.option.node, {})
            if change.remove:
                values.pop(change.option.name, None)
            else:
                values[change.option.name] = change.new
        self.pending.clear()


def _same(a: Any, b: Any) -> bool:
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return list(a) == list(b)
    return (type(a) is type(b) and a == b) or (_number(a) and _number(b) and a == b)


def _number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)
