"""ros.launch.parameters for a node pushed into a namespace (PushRosNamespace), Foxy included."""

from __future__ import annotations

from pathlib import Path

from launch import LaunchContext
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node, PushRosNamespace
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
from dharma_utils.ros import launch as dl

NAME = 'pushed_probe'
NAMES = ('mode', 'plain', 'wild', 'kept')


def _context(pushed: str | None) -> LaunchContext:
    """Return a launch context inside PushRosNamespace(pushed), or at the root for None."""
    context = LaunchContext()
    if pushed is not None:
        PushRosNamespace(pushed).execute(context)
    return context


def _launched(parameters: list, pushed: str | None, namespace: str | None = None) -> dict:
    """Return the values rcl gives a Node(name=NAME) started by real launch_ros in context."""
    context = _context(pushed)
    action = Node(package='p', executable='e', name=NAME, parameters=parameters)
    action._perform_substitutions(context)
    texts = [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]
    files = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            NAME,
            namespace=dl.node_namespace(context) if namespace is None else namespace,
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        values = {n: probe.get_parameter(n).value for n in NAMES if probe.has_parameter(n)}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def _file(tmp_path: Path, stem: str, sections: dict) -> str:
    path = tmp_path / f'{stem}.yaml'
    path.write_text(yaml.safe_dump({k: {'ros__parameters': v} for k, v in sections.items()}))
    return str(path)


@pytest.mark.parametrize('pushed', [None, 'robot1'])
@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_reach_a_pushed_node_without_a_namespace(
    tmp_path, monkeypatch, rewrite, pushed
):
    """Without namespace= a set file's '/**' and '/**/<node>' reach a pushed node; order stays."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    wild = f'/**/{NAME}'
    defaults = _file(tmp_path, 'defaults', {wild: dict.fromkeys(NAMES, 'd')})
    robot = _file(
        tmp_path,
        'robot',
        {'/**': {'mode': 'robot', 'plain': 'robot'}, wild: {'mode': 'robot', 'wild': 'robot'}},
    )
    site = _file(tmp_path, 'site', {'/**': {'mode': 'site'}})
    params = dl.parameters(NAME, defaults, [robot, site], {'kept': 'set'})
    expected = {'mode': 'site', 'plain': 'robot', 'wild': 'robot', 'kept': 'set'}
    assert _launched(params, pushed) == expected


@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_keep_plain_wildcards_for_a_node_namespaced_another_way(
    tmp_path, monkeypatch, rewrite
):
    """A node that gets its namespace without PushRosNamespace still gets every '/**' value."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults = _file(tmp_path, 'defaults', {'/other': {'mode': 'd'}})
    robot = _file(tmp_path, 'robot', {'/**': {'mode': 'robot', 'plain': 'robot'}})
    site = _file(tmp_path, 'site', {'/**': {'mode': 'site'}})
    params = dl.parameters(NAME, defaults, [robot, site], {'kept': 'set'})
    # the launch context pushes nothing; the node's own namespace or a remap puts it in /robot1
    expected = {'mode': 'site', 'plain': 'robot', 'kept': 'set'}
    assert _launched(params, None, namespace='/robot1') == expected


@pytest.mark.parametrize(('pushed', 'name'), [(None, f'/{NAME}'), ('robot1', f'/robot1/{NAME}')])
def test_parameters_name_a_file_on_foxy_when_the_node_starts(tmp_path, monkeypatch, pushed, name):
    """On Foxy the copy names the node in the namespace the launch context gives it."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    plain = _file(tmp_path, 'plain', {'/other': {'mode': 'x'}})
    robot = _file(tmp_path, 'robot', {'/**': {'plain': 'p'}, f'/**/{NAME}': {'wild': 'w'}})
    params = dl.parameters(NAME, plain, [robot])
    assert params[0] == plain  # a file without '/**' sections stays as it is
    written = Node(package='p', executable='e', name=NAME, parameters=params[1:])
    written._perform_substitutions(_context(pushed))
    texts = [s.text for part in written.cmd for s in part if isinstance(s, TextSubstitution)]
    (path,) = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
    sections = yaml.safe_load(Path(path).read_text())
    # '/**' stays as well, for a node that gets its namespace another way
    expected = {'/**': {'plain': 'p'}, name: {'plain': 'p', 'wild': 'w'}}
    assert sections == {key: {'ros__parameters': section} for key, section in expected.items()}


def test_parameters_keep_an_explicit_namespace_over_the_pushed_one(tmp_path, monkeypatch):
    """namespace= still names the node at description time, whatever the launch context says."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    robot = _file(tmp_path, 'robot', {'/**': {'plain': 'p'}})
    params = dl.parameters(NAME, _file(tmp_path, 'defaults', {}), [robot], namespace='robot2')
    sections = yaml.safe_load(Path(params[1]).read_text())
    assert list(sections) == ['/**', f'/robot2/{NAME}']
