"""CI job dev-image: its steps run on the real scripts/dev.sh (docker is a stub that logs)."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import stat
import subprocess

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
TOKEN = 'github_pat_secret'
REPOS = 'repositories:\n  {path}:\n    type: git\n    url: {url}\n    version: {version}\n'
DOCKER = """#!/usr/bin/env bash
# log the call; fail when it matches the pattern in $FAKE/fail
printf '%s\\n' "$*" >> "$FAKE/docker.log"
if [ -f "$FAKE/fail" ] && grep -Eq -- "$(cat "$FAKE/fail")" <<< "$*"; then
    echo "docker stub: this call fails" >&2
    exit 1
fi
"""


def job() -> dict:
    workflow = yaml.safe_load((ROOT / '.github/workflows/ci.yml').read_text(encoding='utf-8'))
    return workflow['jobs']['dev-image']


def git(cwd: Path, *args: str) -> str:
    identity = ['-c', 'user.name=test', '-c', 'user.email=test@example.com']
    return subprocess.run(
        ['git', *identity, *args], cwd=cwd, capture_output=True, text=True, check=True
    ).stdout.strip()


def commit(repo: Path, text: str) -> str:
    (repo / 'file').write_text(text)
    git(repo, 'add', 'file')
    git(repo, 'commit', '-q', '-m', text)
    return git(repo, 'rev-parse', 'HEAD')


@pytest.fixture
def rig(tmp_path):
    """A hub with the real dev.sh, an upstream for each .repos file and the PATH of a runner."""
    commits = {}
    for name in ('stack', 'third'):
        (tmp_path / name).mkdir()
        git(tmp_path / name, 'init', '-q', '-b', 'main')
        commits[name] = commit(tmp_path / name, 'main')
    git(tmp_path / 'stack', 'checkout', '-q', '-b', 'feat/x')
    commits['feat/x'] = commit(tmp_path / 'stack', 'branch')
    git(tmp_path / 'stack', 'checkout', '-q', 'main')
    hub = tmp_path / 'hub'
    for path in ('scripts', 'src/robot_bringup'):
        (hub / path).mkdir(parents=True)
    shutil.copy(ROOT / 'scripts' / 'dev.sh', hub / 'scripts' / 'dev.sh')
    stack, third = ((tmp_path / name).as_uri() for name in ('stack', 'third'))
    (hub / 'dharma.repos').write_text(
        REPOS.format(path='dharma/core/dharma_pkg', url=stack, version='main')
    )
    (hub / 'external.repos').write_text(
        REPOS.format(path='external/third', url=third, version=commits['third'])
    )
    tools = tmp_path / 'bin'  # a runner has no vcstool, and docker is the stub
    tools.mkdir()
    (tools / 'docker').write_text(DOCKER)
    (tools / 'docker').chmod((tools / 'docker').stat().st_mode | stat.S_IEXEC)
    for directory in os.environ['PATH'].split(os.pathsep):
        for tool in Path(directory).glob('*') if Path(directory).is_dir() else ():
            if tool.name != 'vcs' and not (tools / tool.name).exists():
                (tools / tool.name).symlink_to(tool)
    return tmp_path, commits


def run_job(root: Path, branch: str = 'no-such-branch', fail: str = '') -> list:
    """Run the run steps in order the way a runner does; stop at the first one that fails."""
    assert job()['defaults']['run']['shell'] == 'bash'  # bash -eo pipefail, as below
    temp = root / 'runner'
    temp.mkdir()
    if fail:
        (root / 'fail').write_text(fail)
    env = {key: str(value) for key, value in job()['env'].items()}
    env.update(HOME=str(root / 'home'), FAKE=str(root), BRANCH=branch)
    env.update(RUNNER_TEMP=str(temp), GITHUB_PATH=str(temp / 'path'))
    (root / 'home').mkdir()
    results = []
    for step in job()['steps']:
        if 'run' not in step:
            continue
        added = (temp / 'path').read_text().split() if (temp / 'path').exists() else []
        path = os.pathsep.join([*added, str(root / 'bin')])
        secrets = dict.fromkeys(step.get('env', {}), TOKEN)  # the only step variable
        done = subprocess.run(
            ['bash', '--noprofile', '--norc', '-eo', 'pipefail', '-c', step['run']],
            cwd=root / 'hub',
            env={**env, **secrets, 'PATH': path},
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            check=False,
        )
        results.append((step['name'], done.returncode, done.stdout))
        if done.returncode and not step.get('continue-on-error'):
            break
    return results


def job_failed(results: list) -> bool:
    """The job is red when a step failed that does not have continue-on-error."""
    lenient = {step['name'] for step in job()['steps'] if step.get('continue-on-error')}
    return any(code and name not in lenient for name, code, _ in results)


def calls(root: Path) -> list:
    """What docker was asked to do: the compose call, or the command inside the container."""
    log = (root / 'docker.log').read_text().splitlines()
    return [line.split('&& ')[-1].strip() for line in log]


def test_the_pinned_set_is_built_and_tested_in_the_jazzy_dev_container(rig):
    root, commits = rig
    results = run_job(root)
    assert [code for _, code, _ in results] == [0] * len(results), results[-1]
    assert calls(root) == [
        'compose --profile jazzy up -d --build dev-jazzy',
        'colcon build',
        'colcon test-result --delete-yes',
        'colcon test --base-paths src/dharma src/robot_bringup',
        'colcon test-result --verbose',
    ]
    source = root / 'hub' / 'src'
    assert git(source / 'dharma/core/dharma_pkg', 'rev-parse', 'HEAD') == commits['stack']
    assert git(source / 'external/third', 'rev-parse', 'HEAD') == commits['third']
    assert TOKEN not in ''.join(output for _, _, output in results)


def test_a_stack_branch_of_the_same_name_replaces_the_pinned_version(rig):
    root, commits = rig
    results = run_job(root, branch='feat/x')
    assert results[-1][1] == 0, results[-1]
    source = root / 'hub' / 'src'
    assert git(source / 'dharma/core/dharma_pkg', 'rev-parse', 'HEAD') == commits['feat/x']
    assert git(source / 'external/third', 'rev-parse', 'HEAD') == commits['third']


def test_a_push_or_a_pinned_tag_keeps_the_version_of_dharma_repos(rig):
    """Only a pull request branch replaces a version, and only a branch, never a tag pin."""
    assert job()['env']['BRANCH'] == '${{ github.head_ref }}'  # empty on a push to main
    root, commits = rig
    stack = root / 'stack'
    git(stack, 'tag', 'v1', commits['stack'])
    commit(stack, 'main moved on')
    (root / 'hub' / 'dharma.repos').write_text(
        REPOS.format(path='dharma/core/dharma_pkg', url=stack.as_uri(), version='v1')
    )
    results = run_job(root, branch='main')
    assert not job_failed(results), results[-1]
    dep = root / 'hub' / 'src' / 'dharma/core/dharma_pkg'
    assert git(dep, 'rev-parse', 'HEAD') == commits['stack']


@pytest.mark.parametrize(
    ('fail', 'never'),
    [
        ('up -d --build', 'colcon'),  # the Dockerfile does not build
        ('colcon build', 'colcon test'),  # a package (FAST_LIO) does not compile
    ],
)
def test_a_failure_stops_the_job_with_an_annotation(rig, fail, never):
    root, _ = rig
    results = run_job(root, fail=fail)
    name, code, output = results[-1]
    assert code != 0 and job_failed(results), name
    assert '::error title=' in output, output
    assert fail in (root / 'docker.log').read_text().splitlines()[-1]
    assert never not in (root / 'docker.log').read_text()


def test_failing_stack_tests_are_reported_but_do_not_turn_the_job_red(rig):
    """Timed ROS tests of the stack still flake under load: their result does not block."""
    root, _ = rig
    results = run_job(root, fail='colcon test-result --verbose')
    name, code, output = results[-1]
    assert code != 0, name
    assert not job_failed(results)
    assert '::error title=Tests failed (dev image, jazzy, non-blocking)' in output, output


def test_the_image_layers_go_through_the_actions_cache():
    files = job()['env']['COMPOSE_FILE'].split(':')
    assert files[0] == 'compose.yaml'
    base, extra = (yaml.safe_load((ROOT / name).read_text(encoding='utf-8')) for name in files)
    assert list(extra['services']) == ['dev-jazzy']
    assert base['services']['dev-jazzy']['profiles'] == ['jazzy']
    build = extra['services']['dev-jazzy']['build']
    assert all(entry.startswith('type=gha,') for entry in build['cache_from'] + build['cache_to'])
    uses = [step['uses'].split('@')[0] for step in job()['steps'] if 'uses' in step]
    first_run = next(i for i, step in enumerate(job()['steps']) if 'run' in step)
    assert {'docker/setup-buildx-action', 'crazy-max/ghaction-github-runtime'} <= set(
        uses[:first_run]
    )


def test_the_container_starts_without_the_desktop():
    """CI needs no VNC desktop: Xvnc and XFCE would take the CPU of the timed ROS tests."""
    assert str(job()['env']['VNC']) == '0'
    base = yaml.safe_load((ROOT / 'compose.yaml').read_text(encoding='utf-8'))
    assert base['services']['dev-jazzy']['environment']['VNC'] == '${VNC:-1}'


@pytest.mark.parametrize('doc', ['README.md', 'docs/guide/New-Product-from-Template.md'])
def test_the_docs_say_what_dev_image_costs_and_that_its_tests_do_not_block(doc):
    """A product inherits dev-image: its first run builds the image and the whole stack."""
    text = ' '.join((ROOT / doc).read_text(encoding='utf-8').split())
    for fact in ('`dev-image`', 'minutes', 'non-blocking', 'pins'):
        assert fact in text, fact
