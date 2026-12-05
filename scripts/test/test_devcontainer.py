""".devcontainer: one VS Code dev container per distro service of compose.yaml."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SERVICES = yaml.safe_load((ROOT / 'compose.yaml').read_text(encoding='utf-8'))['services']
DISTROS = sorted(name[len('dev-') :] for name in SERVICES if name.startswith('dev-'))


def test_compose_has_the_three_distros():
    assert DISTROS == ['foxy', 'humble', 'jazzy']


def test_no_default_dev_container():
    """A file at the top would make one distro the silent default of VS Code."""
    assert not (ROOT / '.devcontainer' / 'devcontainer.json').exists()


@pytest.mark.parametrize('distro', DISTROS)
def test_dev_container_of_a_distro(distro):
    folder = ROOT / '.devcontainer' / distro
    config = json.loads((folder / 'devcontainer.json').read_text(encoding='utf-8'))
    assert config['name'] == f'dharma ({distro})'
    assert config['service'] == f'dev-{distro}'
    assert config['runServices'] == [f'dev-{distro}']
    assert [(folder / path).resolve() for path in config['dockerComposeFile']] == [
        ROOT / 'compose.yaml'
    ]
    settings = config['customizations']['vscode']['settings']
    assert all(f'/opt/ros/{distro}/' in path for path in settings['python.analysis.extraPaths'])
