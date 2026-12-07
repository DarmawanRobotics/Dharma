"""The product file: which files the console edits and what it watches."""

from __future__ import annotations

from dataclasses import dataclass, fields, replace
import os
from typing import Any

import yaml

from dharma_utils.io import expand

PATH_KEYS = ('site_file', 'env_file', 'env_example')
TOPIC_KEYS = ('namespace', 'battery_topic')


class ProductError(ValueError):
    """The product file is unreadable or invalid."""


@dataclass(frozen=True)
class Panel:
    """An extra monitor panel: any message type on a topic, shown field by field."""

    title: str
    topic: str
    type: str


@dataclass(frozen=True)
class Product:
    """What one product (or a bare Dharma stack) gives the console."""

    title: str = 'Dharma'
    site_file: str = ''
    env_file: str = ''
    env_example: str = ''
    layers: tuple[str, ...] = ()
    restart: str = ''
    hide: tuple[str, ...] = ()
    namespace: str = ''
    battery_topic: str = 'battery'
    report_dir: str = '~'
    report_commands: tuple[str, ...] = ()
    panels: tuple[Panel, ...] = ()

    def with_overrides(self, **values: Any) -> Product:
        """Return a copy with the non-empty command line values applied."""
        given = {k: v for k, v in values.items() if v not in (None, '', ())}
        if 'layers' in given:
            given['layers'] = (*self.layers, *given['layers'])
        return replace(self, **given)


def load_product(path: str) -> Product:
    """Read a product file; relative paths are relative to the file itself."""
    if not path:
        return Product()
    try:
        with open(expand(path), encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as error:
        raise ProductError(f'{path}: {error}') from error
    if not isinstance(data, dict):
        raise ProductError(f'{path}: expected a mapping')
    return product_from(data, os.path.dirname(os.path.realpath(expand(path))))


def product_from(data: dict, base_dir: str) -> Product:
    """Build a product from a parsed file, resolving paths against base_dir."""
    known = {f.name for f in fields(Product)}
    unknown = sorted(set(data) - known)
    if unknown:
        raise ProductError(f'unknown keys {", ".join(unknown)}')
    values = dict(data)
    for key in PATH_KEYS:
        if values.get(key):
            values[key] = resolve(str(values[key]), base_dir)
    values['layers'] = tuple(resolve(str(p), base_dir) for p in values.get('layers') or ())
    for key in ('hide', 'report_commands'):
        values[key] = tuple(str(v) for v in values.get(key) or ())
    values['panels'] = tuple(_panel(p) for p in values.get('panels') or ())
    for key in TOPIC_KEYS:
        if values.get(key):
            values[key] = os.path.expandvars(str(values[key]))
    return Product(**values)


def resolve(path: str, base_dir: str) -> str:
    """Expand ~ and $VARS; a relative result is taken relative to base_dir."""
    path = expand(path)
    return path if os.path.isabs(path) else os.path.normpath(os.path.join(base_dir, path))


def _panel(data: Any) -> Panel:
    if not isinstance(data, dict) or not {'title', 'topic', 'type'} <= set(data):
        raise ProductError(f'panel needs title, topic and type: {data!r}')
    topic = os.path.expandvars(str(data['topic']))
    return Panel(str(data['title']), topic, str(data['type']))
