"""scripts/init_project.py: pure helpers and a conversion of a copy of this repository."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import py_compile
import re
import shutil
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('init_project', ROOT / 'scripts' / 'init_project.py')
init = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = init  # dataclasses resolve string annotations through sys.modules
SPEC.loader.exec_module(init)


def options(**kwargs):
    values = {'name': 'MyRobot', 'package': 'my_robot_bringup', 'robot_ns': 'lite3'}
    return init.Options(**{**values, **kwargs})


def test_snake():
    assert init.snake('MyRobot') == 'my_robot'
    assert init.snake('Molly') == 'molly'
    assert init.snake('LiDARBot2') == 'li_dar_bot2'
    assert init.snake('ABCRobot') == 'abc_robot'


def test_validate():
    assert init.validate(options()) == []
    assert len(init.validate(options(name='my_robot', package='MyPkg', robot_ns='1x'))) == 3
    assert init.validate(options(package='dharma_bringup'))
    assert init.validate(options(package='robot_bringup'))
    assert init.validate(options(package='bad__name'))


def test_replace_package_boundaries():
    text = "robot_bringup robot_bringup/x 'robot_bringup' robot_bringup_ my_robot_bringup2"
    assert init.replace_package(text, 'pkg') == "pkg pkg/x 'pkg' pkg_ my_robot_bringup2"
    assert init.replace_package('ROBOT_BRINGUP probot_bringup', 'pkg') == (
        'ROBOT_BRINGUP probot_bringup'
    )


def test_rename_and_removed():
    rel = 'src/robot_bringup/robot_bringup/x.py'
    assert init.rename_path(rel, 'pkg') == 'src/pkg/pkg/x.py'
    assert init.rename_path('src/robot_bringup/resource/robot_bringup', 'p') == 'src/p/resource/p'
    o = options()
    assert init.removed('tooling/ruff.toml', o)
    assert init.removed('scripts/init_project.py', o)
    assert init.removed('docs/paper/dharma.tex', o)
    assert init.removed('docs/guide/Safety.md', o)
    assert init.removed('docs/pdf/dharma_paper.pdf', o)
    assert not init.removed('.github/workflows/ci.yml', o)
    assert not init.removed('docs/README.md', o)
    assert not init.removed('docs/paper/dharma.tex', options(keep_docs=True))
    # the research artefact and the documentation site stay in the hub (T1)
    assert init.removed('experiments/run_all.py', o)
    assert init.removed('experiments/test/test_e1.py', o)
    assert init.removed('docs/site/package.json', o)
    assert init.removed('.github/workflows/docs.yml', o)
    assert init.removed('scripts/test/test_repos.py', o)
    assert init.removed('scripts/sync_tooling.sh', o)


def test_the_product_is_a_list_of_its_files_not_a_list_of_deletions():
    assert not hasattr(init, 'HUB_ONLY') and not hasattr(init, 'DOCS_ONLY')
    o = options()
    kept = ['src/robot_bringup/config/robot.yaml', 'scripts/setup.sh', 'docker/Dockerfile']
    kept += ['compose.yaml', '.github/workflows/ci.yml', 'LICENSE', 'dharma.repos']
    for rel in kept:
        assert not init.removed(rel, o), rel
    assert init.removed('toolingx/file', o)  # not a product file
    assert init.removed('scripts/setup.sh.orig', o)


def test_edits():
    o = options()
    driver = '      driver:\n        namespace: robot\n        cmd_vel_topic: cmd_vel\n'
    assert init.edit('src/robot_bringup/config/robot.yaml', driver, o) == (
        '      driver:\n        namespace: lite3\n        cmd_vel_topic: cmd_vel\n'
    )
    compose = 'name: dharma\n    image: dharma-dev:humble\n    hostname: dharma-humble\n'
    assert init.edit('compose.yaml', compose, o) == (
        'name: my_robot\n    image: my_robot-dev:humble\n    hostname: my_robot-humble\n'
    )
    for distro in ('foxy', 'humble', 'jazzy'):
        path = f'.devcontainer/{distro}/devcontainer.json'
        text = init.edit(path, f'"name": "dharma ({distro})"', o)
        assert text == f'"name": "my_robot ({distro})"'
    assert not [e for e in init.EDITS if 'tmux' in e[0]]
    assert 'MyRobot' in init.edit('README.md', '# Dharma', o)
    assert '[Unreleased]' in init.edit('CHANGELOG.md', '', o)


@pytest.fixture
def copy(tmp_path):
    """A copy of this repository (no git, no build output, no stack checkouts)."""
    target = tmp_path / 'repo'
    patterns = shutil.ignore_patterns('.git', 'build', 'install', 'log', '__pycache__', '.*_cache')

    def ignore(directory, names):
        # src/dharma and src/external are other repositories (vcs import): init leaves them.
        rel = Path(directory).relative_to(ROOT)
        stack = {n for n in names if (rel / n).as_posix() in init.SKIP_PATHS}
        return patterns(directory, names) | stack

    shutil.copytree(ROOT, target, ignore=ignore, symlinks=True)
    for path in ('docs/paper', 'docs/manual'):
        (target / path).mkdir(parents=True, exist_ok=True)
        (target / path / 'x.tex').write_text('dharma\n')
    return target


def all_text(root: Path) -> str:
    return '\n'.join(
        p.read_text(encoding='utf-8', errors='ignore') for p in root.rglob('*') if p.is_file()
    )


def test_dry_run_changes_nothing(copy, capsys):
    before = sorted(p.relative_to(copy) for p in copy.rglob('*'))
    assert init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--root', str(copy),
                      '--dry-run']) == 0  # fmt: skip
    assert sorted(p.relative_to(copy) for p in copy.rglob('*')) == before
    out = capsys.readouterr().out
    assert 'remove  tooling/ruff.toml' in out
    assert 'src/robot_bringup/package.xml -> src/mr_bringup/package.xml' in out


def test_conversion(copy):
    assert init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--robot-ns', 'lite3',
                      '--root', str(copy)]) == 0  # fmt: skip
    package = copy / 'src' / 'mr_bringup'
    assert not (package / 'mr_bringup').exists()  # dharma_bringup holds the composition
    assert (package / 'resource' / 'mr_bringup').is_file()
    assert not (copy / 'src' / 'robot_bringup').exists()
    assert not (copy / 'tooling').exists()
    assert not (copy / 'scripts' / 'init_project.py').exists()
    assert not (copy / 'docs' / 'paper').exists()
    assert not (copy / 'docs' / 'guide').exists()
    assert not (copy / 'docs' / 'pdf').exists()
    assert (copy / 'ruff.toml').is_file()  # the lint configuration stays
    assert 'robot_bringup' not in all_text(copy)
    # the robot file carries the namespace; a robot_ns in bringup.yaml would replace it
    product = yaml.safe_load((package / 'config' / 'bringup.yaml').read_text()) or {}
    assert 'robot_ns' not in product
    assert "robot('mr_bringup')" in (package / 'launch' / 'robot.launch.py').read_text()
    robot = yaml.safe_load((package / 'config' / 'robot.yaml').read_text())
    assert robot['/**']['ros__parameters']['robot']['driver']['namespace'] == 'lite3'
    assert '<version>0.1.0</version>' in (package / 'package.xml').read_text()
    assert '# MyRobot' in (copy / 'README.md').read_text()
    assert 'name: my_robot' in (copy / 'compose.yaml').read_text()
    for source in package.rglob('*.py'):
        py_compile.compile(str(source), doraise=True)
    assert not (copy / 'scripts' / 'tmux').exists()  # no tmux layouts: the launch files start all
    for script in ('dev.sh', 'setup.sh', 'provision.sh'):
        assert (copy / 'scripts' / script).stat().st_mode & 0o100  # still executable
    with pytest.raises(SystemExit):  # the placeholder is gone: a second run refuses
        init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--root', str(copy)])


def test_init_writes_the_namespace_only_into_the_robot_file(copy):
    init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--robot-ns', 'lite3',
               '--root', str(copy)])  # fmt: skip
    files = [p.relative_to(copy) for p in copy.rglob('*') if p.is_file() and p.suffix != '.md'
             and 'lite3' in p.read_text(encoding='utf-8', errors='ignore')]  # fmt: skip
    # robot.driver.namespace of the robot file; the README names it too
    expected = [f'{init.PKG}/config/robot.yaml']
    assert sorted(files) == [Path(e.replace(init.PKG, 'src/mr_bringup')) for e in expected]
    assert [e[0] for e in init.EDITS if '{ns}' in e[2]] == expected


def test_the_names_of_the_guide_keep_the_line_limit(copy):
    """The first lint run of a product is green: the rename pushes no line over ruff's limit."""
    init.main(['--name', 'MyRobot', '--package', 'my_robot_bringup', '--root', str(copy)])
    limit = int(re.search(r'line-length = (\d+)', (copy / 'ruff.toml').read_text()).group(1))
    too_long = [
        f'{rel}:{number}'
        for rel in init.files(copy)
        if rel.endswith('.py')
        for number, line in enumerate((copy / rel).read_text(encoding='utf-8').splitlines(), 1)
        if len(line) > limit and 'noqa' not in line
    ]
    assert too_long == []


def test_the_product_leaves_out_the_hub_jobs_and_keeps_its_own(copy):
    init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--root', str(copy)])
    assert not (copy / 'experiments').exists()
    assert not (copy / 'docs' / 'site').exists()
    assert not (copy / '.github' / 'workflows' / 'docs.yml').exists()
    for rel in ('.pre-commit-config.yaml', 'docker/Dockerfile', '.github/workflows/ci.yml'):
        assert (copy / rel).is_file(), rel
    ci = yaml.safe_load((copy / '.github' / 'workflows' / 'ci.yml').read_text())
    for job in ci['jobs'].values():  # a product has no experiments/: those steps skip
        for step in job.get('steps', []):
            if 'experiments/' in step.get('run', ''):
                assert '[ -d experiments/test ]' in step['run'], step


def test_files_git_does_not_track_stay(copy):
    import subprocess

    def git(*args):
        subprocess.run(['git', '-C', str(copy), *args], check=True, capture_output=True)

    git('init', '-q')
    git('add', '-A')
    (copy / 'NOTES.md').write_text('local notes\n')  # not tracked: never removed
    (copy / 'experiments' / 'local.py').write_text('x = 1\n')
    init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--root', str(copy)])
    assert (copy / 'NOTES.md').is_file()
    assert (copy / 'experiments' / 'local.py').is_file()
    assert not (copy / 'experiments' / 'run_all.py').exists()  # tracked: removed


def test_keep_docs(copy):
    init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--keep-docs', '--root', str(copy)])
    assert (copy / 'docs' / 'paper' / 'x.tex').is_file()
    assert (copy / 'docs' / 'guide' / 'Safety.md').is_file()
    assert not (copy / 'tooling').exists()


def test_invalid_arguments_exit(copy):
    with pytest.raises(SystemExit):
        init.main(['--name', 'my robot', '--package', 'mr_bringup', '--root', str(copy)])
    assert (copy / 'src' / 'robot_bringup').is_dir()


def test_a_product_keeps_the_brake_tool_and_finds_the_procedure(copy):
    """The braking limits of the robot profile are measured with it on the product's robot."""
    init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--root', str(copy)])
    assert (copy / 'scripts' / 'brake_test.py').is_file()
    readme = (copy / 'README.md').read_text(encoding='utf-8')
    assert 'scripts/brake_test.py' in readme
    link = re.search(r'/docs/guide/(Robot-Profile\.md)#([a-z0-9-]+)', readme)
    assert link, readme
    page = (ROOT / 'docs' / 'guide' / link.group(1)).read_text(encoding='utf-8')
    headings = re.findall(r'(?m)^#+ +(.+)$', page)
    anchors = {re.sub(r'[^a-z0-9 -]', '', h.lower()).replace(' ', '-') for h in headings}
    assert link.group(2) in anchors
