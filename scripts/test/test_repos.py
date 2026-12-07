"""src/dharma: every stack package is in the folder of its layer."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
STACK = ROOT / 'src' / 'dharma'
LAYERS = {
    'core': {'dharma_interfaces', 'dharma_utils'},
    'estimation': {'dharma_localization', 'dharma_mapping', 'dharma_odometry'},
    'perception': {'dharma_perception'},
    'navigation': {'dharma_navigation'},
    'system': {'dharma_bridge', 'dharma_bringup', 'dharma_console', 'dharma_health'},
    'tools': {'dharma_rviz', 'dharma_sim'},
}


def test_every_folder_is_in_its_layer():
    found = {p.name: {d.name for d in p.iterdir() if d.is_dir()} for p in STACK.iterdir()}
    assert found == LAYERS


def test_every_folder_holds_a_package_or_its_packages():
    for layer, names in LAYERS.items():
        for name in names:
            folder = STACK / layer / name
            assert list(folder.glob('package.xml')) or list(folder.glob('*/package.xml')), folder


def test_no_stack_package_carries_its_own_tooling():
    """One lint configuration and one CI at the root (the stack was 13 repositories)."""
    own = ('.github', 'ruff.toml', '.pre-commit-config.yaml', '.prettierrc.yaml', 'deps.repos')
    leftovers = [str(p) for layer in LAYERS for name in LAYERS[layer] for p in
                 (STACK / layer / name).iterdir() if p.name in own]  # fmt: skip
    assert leftovers == []
