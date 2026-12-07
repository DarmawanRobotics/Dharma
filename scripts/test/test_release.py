"""scripts/release.py: one version everywhere, on a temporary copy of the hub."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import shutil
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('release', ROOT / 'scripts' / 'release.py')
release = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = release
SPEC.loader.exec_module(release)

DATE = '2031-02-03'


def every_changelog(root: Path) -> list:
    return [name for name, _ in release.changelogs(root)]


@pytest.fixture
def hub(tmp_path):
    """The files of the hub that hold a version, copied; every [Unreleased] has an entry."""
    paths = [path for path, _, _ in release.version_files(ROOT) if path.exists()]
    paths += [path for _, path in release.changelogs(ROOT)]
    for path in paths:
        target = tmp_path / path.relative_to(ROOT)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(path, target)
    for _, path in release.changelogs(tmp_path):
        text = path.read_text().replace('## [Unreleased]\n', '## [Unreleased]\n\n- a change\n', 1)
        path.write_text(text)
    return tmp_path


def run(hub: Path, capsys, *args: str) -> tuple:
    code = release.main(list(args), root=hub)
    out = capsys.readouterr()
    return code, out.out, out.err


def current(root: Path) -> str:
    versions = set(release.current_versions(root).values())
    assert len(versions) == 1, versions
    return versions.pop()


def bump(version: str) -> str:
    major, minor, _ = release.parse_version(version)
    return f'{major}.{minor + 1}.0'


def test_the_hub_has_every_version_where_the_release_looks():
    assert len(release.current_versions(ROOT)) == 14  # the stack, not the template bringup
    names = every_changelog(ROOT)
    assert names[0] == 'hub'
    assert {'dharma_navigation', 'dharma_control', 'dharma_utils'} <= set(names)
    assert len(names) == 15
    version = bump(current(ROOT))
    changes = release.plan(ROOT, version, DATE, names)  # plans only, writes nothing
    changed = {path.relative_to(ROOT).as_posix() for path, _, _ in changes}
    for name, _ in release.DOC_PATTERNS:
        assert name in changed, f'{name}: the release no longer finds the version there'
    assert 'src/dharma/core/dharma_utils/dharma_utils/__init__.py' in changed
    assert 'src/dharma/navigation/dharma_control/setup.py' in changed
    assert not any(path.startswith('src/robot_bringup') for path in changed)


def test_release_writes_one_version_everywhere(hub, capsys):
    old = current(hub)
    new = bump(old)
    code, out, err = run(hub, capsys, new, '--date', DATE)
    assert code == 0, err
    assert current(hub) == new
    utils = hub / 'src/dharma/core/dharma_utils'
    assert f"version='{new}'" in (utils / 'setup.py').read_text()
    assert f"__version__ = '{new}'" in (utils / 'dharma_utils/__init__.py').read_text()
    assert f'{{\\DharmaVersion}}{{{new}}}' in (hub / 'docs/authors.tex').read_text()
    assert f'(dharma_interfaces {new})' in (hub / 'docs/guide/Topics-and-Services.md').read_text()
    for path, pattern, _ in release.version_files(hub):
        if path.exists():
            assert set(release.set_version(path.read_text(), pattern, new)[1]) == {new}, path
    assert f'updated src/dharma/core/dharma_utils/setup.py: {old} -> {new}' in out
    assert f'git commit -am "chore(release): {new}"' in out
    assert f'git tag v{new}' in out


def test_changelogs_keep_an_empty_unreleased_on_top(hub, capsys):
    old = current(hub)
    new = bump(old)
    assert run(hub, capsys, new, '--date', DATE)[0] == 0
    for _, path in release.changelogs(hub):
        text = path.read_text()
        after = text.split('## [Unreleased]\n', 1)[1]
        assert after.startswith(f'\n## [{new}] - {DATE}\n\n'), path
        released = after.split(f'## [{new}] - {DATE}\n\n', 1)[1].split('\n## [')[0]
        assert released.startswith('- a change\n'), path
        assert f'\n## [{old}] - ' in text, path
    # a second release finds nothing to release
    code, _, err = run(hub, capsys, bump(new))
    assert code == 1
    assert 'nothing under [Unreleased] (--allow-empty hub)' in err


def test_release_changelog_without_older_release():
    text = '# Changelog\n\n## [Unreleased]\n\n### Added\n\n- first\n'
    assert release.release_changelog(text, '0.1.0', DATE, allow_empty=False) == (
        f'# Changelog\n\n## [Unreleased]\n\n## [0.1.0] - {DATE}\n\n### Added\n\n- first\n'
    )


def test_empty_unreleased_needs_allow_empty(hub, capsys):
    # its own CHANGELOG, whatever the real one holds: an empty [Unreleased], one older release
    path = hub / 'src/dharma/tools/dharma_rviz/CHANGELOG.md'
    path.write_text('# Changelog\n\n## [Unreleased]\n\n## [0.1.0] - 2030-01-01\n\n- first\n')
    new = bump(current(hub))
    code, _, err = run(hub, capsys, new)
    assert code == 1
    assert 'CHANGELOG.md: nothing under [Unreleased] (--allow-empty dharma_rviz)' in err
    assert current(hub) != new  # nothing written
    code, _, err = run(hub, capsys, new, '--date', DATE, '--allow-empty', 'dharma_rviz')
    assert code == 0, err
    assert f'## [{new}] - {DATE}\n\n{release.EMPTY_NOTE}\n' in path.read_text()


@pytest.mark.parametrize('version', ['0.0.1', '0.3', 'v1.0.0', '1.0.0-rc1'])
def test_refuses_a_version_not_greater_or_not_semver(hub, capsys, version):
    code, _, err = run(hub, capsys, version)
    assert code == 1
    assert 'refused' in err


def test_refuses_the_current_version(hub, capsys):
    old = current(hub)
    code, _, err = run(hub, capsys, old)
    assert code == 1
    assert f'{old} is not greater than the current version {old}' in err


def test_refuses_a_bad_date_and_an_unknown_allow_empty(hub, capsys):
    new = bump(current(hub))
    assert run(hub, capsys, new, '--date', '2031-13-01')[0] == 1
    assert run(hub, capsys, new, '--date', '20310203')[0] == 1
    code, _, err = run(hub, capsys, new, '--allow-empty', 'nope')
    assert code == 1
    assert 'no CHANGELOG named nope' in err


def test_dry_run_writes_nothing(hub, capsys):
    before = {path: path.read_text() for path in hub.rglob('*') if path.is_file()}
    new = bump(current(hub))
    code, out, _ = run(hub, capsys, new, '--dry-run', '--date', DATE)
    assert code == 0
    assert {path: path.read_text() for path in before} == before
    assert f'would update docs/authors.tex: {current(hub)} -> {new}' in out
    assert 'files to change' in out
