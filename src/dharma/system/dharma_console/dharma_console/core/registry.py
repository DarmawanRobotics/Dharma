"""Nodes registered by installed packages (entry point group dharma.console)."""

from __future__ import annotations

from dataclasses import dataclass
import os
from typing import Any, Callable

from dharma_utils.plugins.registry import entry_points

GROUP = 'dharma.console'


@dataclass(frozen=True)
class NodeSpec:
    """A node's menu section and its configuration dataclasses with their prefixes."""

    name: str
    section: str
    configs: tuple[tuple[type, str], ...]
    package: str


@dataclass(frozen=True)
class Registry:
    """Every registered node, the packages' default parameter files and load problems."""

    nodes: dict[str, NodeSpec]
    defaults: tuple[str, ...] = ()
    problems: tuple[str, ...] = ()


def discover(share_dir: Callable[[str], str], found: list | None = None) -> Registry:
    """Load every provider; a broken one is reported, never fatal."""
    nodes, defaults, problems = {}, [], []
    for entry in entry_points(GROUP) if found is None else found:
        try:
            data = entry.load()()
            specs, files = parse_provider(data, share_dir)
        except Exception as error:  # a broken provider must not stop the console
            problems.append(f'{entry.name}: {error}')
            continue
        nodes.update({s.name: s for s in specs})
        defaults += files
    return Registry(nodes, tuple(defaults), tuple(problems))


def parse_provider(data: Any, share_dir: Callable[[str], str]) -> tuple[list[NodeSpec], list]:
    """Return the node specs and default files of one provider's data."""
    if not isinstance(data, dict) or 'package' not in data:
        raise ValueError('expected {package, defaults, nodes}')
    package = str(data['package'])
    share = share_dir(package) if data.get('defaults') else ''
    files = [os.path.join(share, str(f)) for f in data.get('defaults') or ()]
    specs = [_node(n, package) for n in data.get('nodes') or ()]
    return specs, [f for f in files if os.path.isfile(f)]


def _node(data: Any, package: str) -> NodeSpec:
    if not isinstance(data, dict) or 'node' not in data:
        raise ValueError(f'a node needs a name: {data!r}')
    configs = tuple((cls, str(prefix)) for cls, prefix in data.get('configs') or ())
    return NodeSpec(str(data['node']), str(data.get('section') or 'Other'), configs, package)
