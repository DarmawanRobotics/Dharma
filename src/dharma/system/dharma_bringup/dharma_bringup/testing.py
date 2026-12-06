"""Helpers for a product's tests: shipped overrides that only restate a package default."""

# A product's test builds the table from the dharma.console entry points of the built stack:
#     for ep in entry_points(group='dharma.console'):
#         info = ep.load()()
#         files = [bringup.load_params(share(info['package'], f)) for f in info['defaults']]
#         defaults.update(testing.package_defaults(info, files))
#     assert testing.restated(bringup.load_params('config/stack.yaml'), defaults, ALLOWED) == []

from __future__ import annotations

from dataclasses import replace

from dharma_bringup.bringup import WILDCARD, flatten
from dharma_utils.config import Entry, coerce, entries


def _sections(data: dict) -> dict:
    """Return the sections of a parameter file by node name without a leading slash."""
    return {name if name == WILDCARD else name.lstrip('/'): s for name, s in data.items()}


def _with_default(entry: Entry, raw) -> Entry:
    """Return the entry with raw as its default when raw is a valid value of it."""
    value, problem = coerce(entry, raw)
    return entry if problem else replace(entry, default=value)


def package_defaults(entry: dict, files: list[dict]) -> dict[str, dict[str, Entry]]:
    """Return node -> {parameter: Entry} of one nodes() entry; package files override fields."""
    out = {}
    for node in entry['nodes']:
        name = node['node']
        table = {
            e.name: _with_default(e, e.default)
            for cls, prefix in node['configs']
            for e in entries(cls, prefix)
        }
        for data in map(_sections, files):
            for section in (WILDCARD, name):  # a node's own section wins over '/**'
                params = flatten(data.get(section, {}).get('ros__parameters', {}))
                for key, raw in params.items():
                    if key in table:
                        table[key] = _with_default(table[key], raw)
        out[name] = table
    return out


def restated(overrides: dict, defaults: dict, allowed=()) -> list[str]:
    """Return 'node:parameter' of each override equal to its package default, except allowed."""
    found = []
    for node, section in _sections(overrides).items():
        table = {} if node == WILDCARD else defaults.get(node, {})
        for key, raw in flatten(section.get('ros__parameters', {})).items():
            entry = table.get(key)
            if entry is None:
                continue  # an unknown node or parameter is the typo check's business
            value, problem = coerce(entry, raw)
            name = f'{node}:{key}'
            if problem is None and value == entry.default and name not in allowed:
                found.append(name)
    return sorted(found)
