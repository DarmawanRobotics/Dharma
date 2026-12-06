"""Everything menuconfig edits, loaded from the product's files."""

from __future__ import annotations

from dataclasses import dataclass, field
import os
from typing import Callable

import yaml

from dharma_console.core.envfile import EnvFile, parse_example
from dharma_console.core.envstore import EnvStore
from dharma_console.core.menu import Menu, build_menu
from dharma_console.core.params import (
    Layers,
    ParamsError,
    node_key,
    parse_params,
    read_layer,
    section_name,
)
from dharma_console.core.product import Product
from dharma_console.core.registry import discover
from dharma_console.core.sitefile import SiteFile
from dharma_console.core.store import ConfigStore


@dataclass
class ConfigSession:
    """The stores behind the menu, and what went wrong while loading."""

    product: Product
    store: ConfigStore
    site: SiteFile
    env: EnvStore | None
    menu: Menu
    problems: list[str] = field(default_factory=list)
    wildcard: bool = True

    def site_text(self) -> str:
        """Return the site file with the pending edits applied."""
        edited = SiteFile(self.site.text(), self.product.namespace, self.wildcard)
        for change in self.store.changes():
            if change.remove:
                edited.remove(change.option.node, change.option.name)
            else:
                edited.set(change.option.node, change.option.name, change.new)
        return edited.text()

    def dirty(self) -> bool:
        """Return True with unsaved edits."""
        return bool(self.store.pending or (self.env and self.env.pending))

    def committed(self, site_text: str) -> None:
        """Take the saved texts as the new state."""
        self.site = SiteFile(site_text, self.product.namespace, self.wildcard)
        self.store.commit()
        if self.env is not None:
            self.env.commit()


def read_text(path: str) -> str:
    """Return a file's text, '' when it does not exist."""
    if not path or not os.path.exists(path):
        return ''
    with open(path, encoding='utf-8') as f:
        return f.read()


def unapplied(files, namespace: str, nodes, wildcard: bool = True) -> list[str]:
    """Return a problem for every section that misses the robot's node, with the key to use."""
    ns = namespace.strip().strip('/')
    problems = []
    for path, keys in files:
        for node, key in keys.items():
            if node.startswith('/**/'):
                use = section_name(node_key(key, ns), ns, False)
                why = 'Foxy matches a section only by /** or by the full name'
            elif ns and node.startswith('/') and node[1:] in nodes:
                use = section_name(node[1:], ns, wildcard)
                why = f'ROS reads it as {node}, not /{ns}{node}'
            else:
                continue
            problems.append(f'{path}: section "{key}" is not applied: {why}; key it {use}')
    return problems


def open_session(
    product: Product, share_dir: Callable[[str], str], found=None, wildcard: bool = True
) -> ConfigSession:
    """Load the registry, the layers, the site file and the env file (wildcard: not Foxy)."""
    registry = discover(share_dir, found)
    problems = list(registry.problems)
    layers = []
    # On Foxy the launch helper rewrites /**/<node> in the package defaults, not in other files.
    paths = [(p, True) for p in registry.defaults] + [(p, wildcard) for p in product.layers]
    for path, wild in paths:
        try:
            layers.append(read_layer(path, namespace=product.namespace, wildcard=wild))
        except ParamsError as error:
            problems.append(str(error))
        if not os.path.exists(path):
            problems.append(f'{path}: not found')
    text = read_text(product.site_file)
    ns, site_keys = product.namespace, {}
    try:
        site_values = parse_params(
            yaml.safe_load(text), product.site_file, ns, site_keys, wildcard
        )
    except (ParamsError, yaml.YAMLError) as error:
        raise ParamsError(f'{product.site_file}: {error}') from error
    files = [(layer.path, layer.keys) for layer in layers] + [(product.site_file, site_keys)]
    problems += unapplied(files, ns, registry.nodes, wildcard)
    store = ConfigStore(registry, Layers(layers), site_values, product.hide)
    env = None
    if product.env_file:
        keys = parse_example(read_text(product.env_example))
        env = EnvStore(keys, EnvFile(read_text(product.env_file)))
    env_name = os.path.basename(product.env_file)
    menu = build_menu(product.title, store, env, env_name)
    site = SiteFile(text, product.namespace, wildcard)
    return ConfigSession(product, store, site, env, menu, problems, wildcard)
