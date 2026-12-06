"""scripts/sync_tooling.sh: the default finds every checkout under src/dharma/<layer>/."""

from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]


def make_hub(tmp_path: Path) -> Path:
    """A copy of the script and tooling/ with two layered checkouts and one third-party one."""
    hub = tmp_path / 'hub'
    (hub / 'scripts').mkdir(parents=True)
    shutil.copy(ROOT / 'scripts' / 'sync_tooling.sh', hub / 'scripts' / 'sync_tooling.sh')
    shutil.copytree(ROOT / 'tooling', hub / 'tooling')
    for repo in ('src/dharma/core/dharma_utils', 'src/dharma/tools/dharma_sim', 'src/external/x'):
        (hub / repo / '.git').mkdir(parents=True)
    return hub


def run(hub: Path, *args: str) -> subprocess.CompletedProcess:
    script = hub / 'scripts' / 'sync_tooling.sh'
    command = ['bash', str(script), *args]
    return subprocess.run(command, capture_output=True, text=True, check=False)


def test_default_syncs_every_layered_checkout(tmp_path):
    hub = make_hub(tmp_path)
    result = run(hub)
    assert result.returncode == 0, result.stderr
    for repo in ('core/dharma_utils', 'tools/dharma_sim'):
        checkout = hub / 'src' / 'dharma' / repo
        assert (checkout / 'ruff.toml').is_file(), repo
        assert (checkout / '.github' / 'workflows' / 'ci.yml').is_file(), repo
    assert not (hub / 'src' / 'external' / 'x' / 'ruff.toml').exists()


def test_check_lists_the_layered_checkouts_that_differ(tmp_path):
    hub = make_hub(tmp_path)
    result = run(hub, '--check')
    assert result.returncode == 1
    assert 'src/dharma/core/dharma_utils/ruff.toml' in result.stdout
    assert 'src/dharma/tools/dharma_sim/ruff.toml' in result.stdout
