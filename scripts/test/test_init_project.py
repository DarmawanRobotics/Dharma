"""scripts/init_project.py: pure helpers and a conversion of a copy of this repository."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import py_compile
import re
import shutil
import sys

import pytest
from tracked import repo_files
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
    assert init.removed('scripts/test/test_x.py', o)
    assert init.removed('scripts/init_project.py', o)
    assert init.removed('docs/paper/dharma.tex', o)
    assert init.removed('docs/guide/Safety.md', o)
    assert init.removed('docs/pdf/dharma_paper.pdf', o)
    assert init.removed('scripts/docs_fresh.py', o)
    assert not init.removed('scripts/docs_fresh.py', options(keep_docs=True))
    assert not init.removed('.github/workflows/ci.yml', o)
    assert not init.removed('docs/README.md', o)
    assert not init.removed('docs/paper/dharma.tex', options(keep_docs=True))
    assert not init.removed('scripts/testx/file', o)
    assert not init.removed('scripts/update_stack.sh', o)  # how a product moves its stack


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


def copy_repository(root: Path, target: Path) -> Path:
    """Copy the files git tracks at root, the stack and the vendor checkouts left out."""
    # src/dharma (the stack) and src/external (vendor checkouts): init leaves them as they are.
    # Worktrees (.wt/) and build output are not tracked, so they are never copied.
    for source in repo_files(root):
        rel = source.relative_to(root)
        if any(rel.as_posix().startswith(f'{path}/') for path in init.SKIP_PATHS):
            continue
        (target / rel).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target / rel, follow_symlinks=False)
    return target


@pytest.fixture
def copy(tmp_path):
    """A copy of this repository (no git, no build output, no stack checkouts)."""
    target = copy_repository(ROOT, tmp_path / 'repo')
    for path in ('docs/paper', 'docs/manual'):
        (target / path).mkdir(parents=True, exist_ok=True)
        (target / path / 'x.tex').write_text('dharma\n')
    return target


def test_the_copy_leaves_worktrees_and_build_output_out(tmp_path):
    """A hub with worktrees under .wt/ and build-*/install-* folders copies the same files."""
    import subprocess

    hub = tmp_path / 'hub'
    (hub / 'scripts').mkdir(parents=True)
    (hub / 'scripts' / 'a.py').write_text('a = 1\n')
    subprocess.run(['git', '-C', str(hub), 'init', '-q'], check=True)
    subprocess.run(['git', '-C', str(hub), 'add', '.'], check=True)
    before = sorted(p.relative_to(tmp_path / 'one') for p in
                    copy_repository(hub, tmp_path / 'one').rglob('*'))  # fmt: skip
    for folder in ('.wt/sys/scripts', '.wt/sys/install-jazzy/lib', 'build-foxy/x', 'install/x'):
        (hub / folder).mkdir(parents=True)
        (hub / folder / 'b.py').write_text('b = 1\n')
    after = copy_repository(hub, tmp_path / 'two')
    assert sorted(p.relative_to(after) for p in after.rglob('*')) == before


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
    assert 'remove  scripts/init_project.py' in out
    assert 'src/robot_bringup/package.xml -> src/mr_bringup/package.xml' in out


def test_conversion(copy):
    assert init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--robot-ns', 'lite3',
                      '--root', str(copy)]) == 0  # fmt: skip
    package = copy / 'src' / 'mr_bringup'
    assert not (package / 'mr_bringup').exists()  # dharma_bringup holds the composition
    assert (package / 'resource' / 'mr_bringup').is_file()
    assert not (copy / 'src' / 'robot_bringup').exists()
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


def test_keep_docs(copy):
    init.main(['--name', 'MyRobot', '--package', 'mr_bringup', '--keep-docs', '--root', str(copy)])
    assert (copy / 'docs' / 'paper' / 'x.tex').is_file()
    assert (copy / 'docs' / 'guide' / 'Safety.md').is_file()
    assert not (copy / 'scripts' / 'test').exists()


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
