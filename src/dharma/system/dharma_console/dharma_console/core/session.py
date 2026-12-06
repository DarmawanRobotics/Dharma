"""Everything menuconfig edits, loaded from the product's files."""

from __future__ import annotations

from dataclasses import dataclass, field
import os
from typing import Callable

import yaml

from dharma_console.core.envfile import EnvFile, parse_example
from dharma_console.core.envstore import EnvStore
from dharma_console.core.menu import Menu, build_menu
from dharma_console.core.params import Layers, ParamsError, parse_params, read_layer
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

    def site_text(self) -> str:
        """Return the site file with the pending edits applied."""
        edited = SiteFile(self.site.text(), self.product.namespace)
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
        self.site = SiteFile(site_text, self.product.namespace)
        self.store.commit()
        if self.env is not None:
            self.env.commit()


def read_text(path: str) -> str:
    """Return a file's text, '' when it does not exist."""
    if not path or not os.path.exists(path):
        return ''
    with open(path, encoding='utf-8') as f:
        return f.read()


def outside_namespace(layers, site_values: dict, product: Product, nodes) -> list[str]:
    """Return a problem for every <node> or /<node> section that misses the robot's namespace."""
    ns = product.namespace.strip().strip('/')
    files = [(layer.path, layer.params) for layer in layers]
    files.append((product.site_file, site_values))
    return [
        f'{path}: section "{key[1:]}" does not reach {key[1:]} under /{ns}; '
        f'key it /{ns}/{key[1:]} or /**/{key[1:]}'
        for path, params in files
        for key in params
        if ns and key.startswith('/') and key[1:] in nodes
    ]


def open_session(product: Product, share_dir: Callable[[str], str], found=None) -> ConfigSession:
    """Load the registry, the layers, the site file and the env file."""
    registry = discover(share_dir, found)
    problems = list(registry.problems)
    layers = []
    for path in (*registry.defaults, *product.layers):
        try:
            layers.append(read_layer(path, namespace=product.namespace))
        except ParamsError as error:
            problems.append(str(error))
        if not os.path.exists(path):
            problems.append(f'{path}: not found')
    text = read_text(product.site_file)
    try:
        site_values = parse_params(yaml.safe_load(text), product.site_file, product.namespace)
    except (ParamsError, yaml.YAMLError) as error:
        raise ParamsError(f'{product.site_file}: {error}') from error
    problems += outside_namespace(layers, site_values, product, registry.nodes)
    store = ConfigStore(registry, Layers(layers), site_values, product.hide)
    env = None
    if product.env_file:
        keys = parse_example(read_text(product.env_example))
        env = EnvStore(keys, EnvFile(read_text(product.env_file)))
    env_name = os.path.basename(product.env_file)
    menu = build_menu(product.title, store, env, env_name)
    return ConfigSession(product, store, SiteFile(text, product.namespace), env, menu, problems)
