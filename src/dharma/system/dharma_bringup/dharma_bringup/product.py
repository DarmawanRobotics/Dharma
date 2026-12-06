"""A product's config/bringup.yaml: its launch argument defaults, checked (no ROS)."""

from __future__ import annotations

import os

import yaml

from dharma_bringup.bringup import BringupError
from dharma_bringup.stack import Options, flag
from dharma_utils.config import ConfigError, build, entries

SIM_BLOCK = 'sim'  # the block of config/bringup.yaml that only sim() reads


def product_defaults(path: str, sim_names, sim_own: dict) -> tuple[dict, dict]:
    """Read a product's config/bringup.yaml -> (argument defaults, its sim: block) as text."""
    if not os.path.isfile(path):
        return {}, {}
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as error:
        raise BringupError(f'{path}: {error}') from error
    if not isinstance(data, dict):
        raise BringupError(f'{path}: expected a mapping of launch arguments')
    data = dict(data)
    block = data.pop(SIM_BLOCK, None) or {}
    if not isinstance(block, dict):
        raise BringupError(f'{path}: "{SIM_BLOCK}" needs a mapping of launch arguments')
    names = [entry.name for entry in entries(Options)]
    sim = _defaults(f'{path} {SIM_BLOCK}:', block, sim_names, sim_own)
    return _defaults(f'{path}:', data, names, {}), sim


def _defaults(where: str, values: dict, names, own: dict) -> dict:
    """Check defaults of the Options fields names (and own: name -> type); return them as text."""
    known = set(names)
    unknown = sorted(set(values) - known - set(own))
    if unknown:
        raise BringupError(f'{where} unknown launch arguments {", ".join(unknown)} (typo?)')
    try:
        build(Options, {k: v for k, v in values.items() if k in known})
    except ConfigError as error:
        raise BringupError(f'{where} {error}') from error
    for name, kind in own.items():
        if name in values and not isinstance(values[name], kind):
            raise BringupError(f'{where} {name}: expected {kind.__name__}')
    return {k: flag(v) if isinstance(v, bool) else str(v) for k, v in values.items()}
