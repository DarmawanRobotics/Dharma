"""dharma.repos: every stack repository is checked out into the folder of its layer."""

from __future__ import annotations

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
REPOS = yaml.safe_load((ROOT / 'dharma.repos').read_text(encoding='utf-8'))['repositories']
LAYERS = {
    'core': {'dharma_interfaces', 'dharma_utils'},
    'estimation': {'dharma_localization', 'dharma_mapping', 'dharma_odometry'},
    'perception': {'dharma_perception'},
    'navigation': {'dharma_navigation'},
    'system': {'dharma_bringup', 'dharma_console', 'dharma_health'},
    'tools': {'dharma_rviz', 'dharma_sim'},
}


def test_paths_are_dharma_layer_repository():
    for path, repo in REPOS.items():
        top, layer, name = path.split('/')
        assert top == 'dharma' and layer in LAYERS, path
        assert repo['url'].endswith(f'/{name}.git'), path


def test_every_repository_is_in_its_layer():
    found = {layer: set() for layer in LAYERS}
    for path in REPOS:
        _, layer, name = path.split('/')
        found[layer].add(name)
    assert found == LAYERS
