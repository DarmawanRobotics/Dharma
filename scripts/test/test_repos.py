"""src/dharma: every stack package is in the folder of its layer."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
STACK = ROOT / 'src' / 'dharma'
LAYERS = {
    'core': {'dharma_interfaces', 'dharma_utils'},
    'estimation': {'dharma_localization', 'dharma_mapping', 'dharma_odometry'},
    'perception': {'dharma_perception'},
    'navigation': {'dharma_navigation', 'dharma_control', 'dharma_neupan'},
    'system': {'dharma_bridge', 'dharma_bringup', 'dharma_console', 'dharma_health'},
    'tools': {'dharma_rviz', 'dharma_sim'},
}


def test_every_folder_is_in_its_layer():
    found = {p.name: {d.name for d in p.iterdir() if d.is_dir()} for p in STACK.iterdir()}
    assert found == LAYERS


def test_every_folder_is_one_package_of_that_name():
    for layer, names in LAYERS.items():
        for name in names:
            manifest = STACK / layer / name / 'package.xml'
            assert f'<name>{name}</name>' in manifest.read_text(), manifest


def test_every_package_has_its_own_readme_changelog_and_license():
    missing = [str(STACK / layer / name / file) for layer in LAYERS for name in LAYERS[layer]
               for file in ('README.md', 'CHANGELOG.md', 'LICENSE')
               if not (STACK / layer / name / file).is_file()]  # fmt: skip
    assert missing == []


def test_no_stack_package_carries_its_own_tooling():
    """One lint configuration and one CI at the root (the stack was 13 repositories)."""
    own = ('.github', 'ruff.toml', '.pre-commit-config.yaml', '.prettierrc.yaml', 'deps.repos')
    leftovers = [str(p) for layer in LAYERS for name in LAYERS[layer] for p in
                 (STACK / layer / name).iterdir() if p.name in own]  # fmt: skip
    assert leftovers == []
