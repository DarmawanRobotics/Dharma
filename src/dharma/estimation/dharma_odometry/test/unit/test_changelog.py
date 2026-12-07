from __future__ import annotations

import ast
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
NEEDS = re.compile(r'Needs\s+dharma_utils\s+with\s+[^.]*?`ros\.launch\.(\w+)`')


def unreleased() -> str:
    """The newest entries: [Unreleased], or the latest release when [Unreleased] is empty."""
    text = (ROOT / 'CHANGELOG.md').read_text()
    sections = text.split('## [Unreleased]', 1)[1].split('\n## [')
    newest = sections[0]
    if not newest.strip() and len(sections) > 1:
        newest = sections[1].split('\n', 1)[1]
    return newest


def newest_naming(marker: str) -> str:
    """The newest section of the CHANGELOG, [Unreleased] first, that contains the marker."""
    text = (ROOT / 'CHANGELOG.md').read_text().split('## [Unreleased]', 1)[1]
    found = [section for section in text.split('\n## [') if marker in ' '.join(section.split())]
    assert found, f'no CHANGELOG section names {marker}'
    return found[0]


def launch_calls() -> set:
    tree = ast.parse((ROOT / 'launch' / 'odometry.launch.py').read_text())
    return {
        node.func.attr
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and isinstance(node.func.value, ast.Name)
        and node.func.value.id == 'dl'
    }


def test_the_dharma_utils_the_changelog_needs_is_what_the_launch_calls():
    needed = set(NEEDS.findall(' '.join(newest_naming('Needs dharma_utils').split())))
    assert needed, 'the [Unreleased] section names no dharma_utils requirement'
    assert needed <= launch_calls(), f'not called by the launch: {needed - launch_calls()}'


def readme_defaults() -> dict:
    rows = re.findall(r'(?m)^\| `([\w.]+)` +\| `([^`]*)` +\|', (ROOT / 'README.md').read_text())
    return dict(rows)


def test_the_defaults_the_changelog_names_are_the_readme_defaults():
    named = re.findall(r'`([\w.]+)` \(default `([^`]*)`', ' '.join(unreleased().split()))
    assert named, 'the [Unreleased] section names no default'
    table = readme_defaults()
    wrong = {name: value for name, value in named if table.get(name, value) != value}
    assert not wrong, f'the README defaults are {[table[n] for n in wrong]}: {wrong}'


def test_the_changelog_does_not_call_the_preset_unread():
    assert 'presets' in (ROOT / 'launch' / 'odometry.launch.py').read_text()
    assert 'nothing reads it' not in ' '.join(unreleased().split())


def methods_without_preset() -> set:
    text = (ROOT / 'launch' / 'odometry.launch.py').read_text()
    methods = ast.literal_eval(re.search(r'(?m)^METHODS = (\(.*?\))', text).group(1))
    presets = ROOT / 'config' / 'presets'
    return {m for m in methods if m != 'external' and not (presets / f'{m}.yaml').is_file()}


def test_the_breaking_entry_names_every_estimator_left_without_a_preset():
    """An estimator without a preset loses the old defaults: the Breaking entry says so."""
    breaking = unreleased().split('### Breaking', 1)[1].split('\n### ', 1)[0]
    missing = {m for m in methods_without_preset() if f'method:={m}' not in breaking}
    assert not missing, f'the Breaking entry does not name {missing}'


def test_the_readme_says_what_an_estimator_without_a_preset_must_set():
    """The README section of such an estimator names the values the preset would give."""
    readme = (ROOT / 'README.md').read_text()
    for method in methods_without_preset():
        marker = f'`method:={method}`'
        assert marker in readme, f'the README never names {marker}'
        section = readme.split(marker, 1)[1].split('\n## ', 1)[0]
        for name in ('odom_topic', 'imu_topic', 'restart.at_origin'):
            assert f'`{name}' in section, (method, name)


LEG_KILO = re.compile(r'leg[-_ ]?kilo', re.IGNORECASE)
# files a user reads or the build uses; the CHANGELOG keeps the history, the launch names it
# only to refuse it (test_launch.py)
SHIPPED = ('README.md', 'docs', 'config', 'package.xml', 'setup.py', '.github')


def test_nothing_shipped_names_leg_kilo():
    files = [ROOT / name for name in SHIPPED]
    files = [f for top in files for f in ([top] if top.is_file() else top.rglob('*'))]
    files = [f for f in files if '__pycache__' not in f.parts]
    named = [
        str(f.relative_to(ROOT))
        for f in files
        if f.is_file() and LEG_KILO.search(f.read_text(errors='replace'))
    ]
    assert not named, f'Leg-KILO is dropped but named in {named}'


def test_the_breaking_entry_says_how_to_move_off_leg_kilo():
    text = ' '.join(newest_naming('`method:=leg_kilo`').split())
    assert 'BREAKING CHANGE' in text
    entry = text.split('`method:=leg_kilo`', 1)
    assert 'method:=external' in entry[1][:600], 'the entry gives no migration'


def test_the_breaking_entry_says_what_method_external_must_set_now():
    """0.3.0 moved Leg-KILO users to method:=external, which now has no odom_topic."""
    breaking = unreleased().split('### Breaking', 1)[1].split('\n### ', 1)[0]
    entry = ' '.join(breaking.split()).split('`method:=external`', 1)
    assert len(entry) == 2, 'the Breaking entry does not name method:=external'
    assert 'odom_topic' in entry[1], 'method:=external watches nothing unless odom_topic is set'
    assert 'restart.at_origin' in entry[1], 'the entry leaves out the origin restart rule'
