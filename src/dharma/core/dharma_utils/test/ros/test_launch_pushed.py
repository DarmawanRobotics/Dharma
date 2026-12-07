"""ros.launch.parameters: every file reaches its node on Foxy too, in a namespace or not."""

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


def _launched(parameters: list, pushed: str | None, namespace: str | None = None) -> dict:
    """Return the values rcl gives a Node(name=NAME) started by real launch_ros."""
    context = LaunchContext()
    if pushed is not None:
        PushRosNamespace(pushed).execute(context)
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
    path.write_text(
        yaml.safe_dump({k: {'ros__parameters': v} for k, v in sections.items()}, sort_keys=False)
    )
    return str(path)


def _files(tmp_path: Path) -> tuple:
    """Return defaults, robot and site files that use '/**' and '/**/<node>' sections."""
    wild = f'/**/{NAME}'
    defaults = _file(
        tmp_path, 'defaults', {wild: dict.fromkeys(NAMES, 'd'), '/**/other': {'mode': 'x'}}
    )
    robot = _file(
        tmp_path,
        'robot',
        {'/**': {'mode': 'robot', 'plain': 'robot'}, wild: {'mode': 'node', 'wild': 'robot'}},
    )
    site = _file(tmp_path, 'site', {'/**': {'mode': 'site'}})
    return defaults, robot, site


@pytest.mark.parametrize('pushed', [None, 'robot1'])
@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_reach_a_pushed_node_without_a_namespace(
    tmp_path, monkeypatch, rewrite, pushed
):
    """A file's '/**' and '/**/<node>' reach a node under PushRosNamespace; a later file wins."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults, robot, site = _files(tmp_path)
    params = dl.parameters(NAME, defaults, [robot, site], {'kept': 'set'})
    expected = {'mode': 'site', 'plain': 'robot', 'wild': 'robot', 'kept': 'set'}
    assert _launched(params, pushed) == expected


@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_reach_a_node_namespaced_another_way(tmp_path, monkeypatch, rewrite):
    """A node in /robot1 by its own namespace or a remap gets every section too."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults, robot, site = _files(tmp_path)
    params = dl.parameters(NAME, defaults, [robot, site], {'kept': 'set'})
    expected = {'mode': 'site', 'plain': 'robot', 'wild': 'robot', 'kept': 'set'}
    assert _launched(params, None, namespace='/robot1') == expected


@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_put_a_later_node_section_over_an_earlier_wildcard(
    tmp_path, monkeypatch, rewrite
):
    """A later file's '/**/<node>' beats an earlier file's '/**', and the defaults' own."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults = _file(tmp_path, 'defaults', {'/**': {'mode': 'd', 'plain': 'd'}})
    robot = _file(tmp_path, 'robot', {'/**': {'mode': 'robot'}})
    site = _file(tmp_path, 'site', {f'/**/{NAME}': {'mode': 'site'}})
    params = dl.parameters(NAME, defaults, [robot, site])
    assert _launched(params, 'robot1') == {'mode': 'site', 'plain': 'd'}


def test_parameters_hand_foxy_a_plain_wildcard_copy_per_node(tmp_path, monkeypatch):
    """On Foxy each file with '/**' or '/**/' becomes a copy keyed '/**' for that node."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults, robot, site = _files(tmp_path)
    full = _file(tmp_path, 'full', {'/**': {'plain': 'p'}, f'/{NAME}': {'mode': 'f'}})
    named = _file(tmp_path, 'named', {f'/{NAME}': {'wild': 'n'}})
    params = dl.parameters(NAME, defaults, [robot, site, full, named])
    assert all(isinstance(entry, str) for entry in params)
    assert params[4] == named  # no '/**' or '/**/' section: the file stays as it is
    copies = [yaml.safe_load(Path(entry).read_text()) for entry in params[:4]]
    # each copy holds the node's values up to its file, in the order rcl applies them
    values = {'mode': 'robot', 'plain': 'robot', 'wild': 'robot', 'kept': 'd'}
    assert copies == [
        {'/**': {'ros__parameters': dict.fromkeys(NAMES, 'd')}},
        {'/**': {'ros__parameters': values}},
        {'/**': {'ros__parameters': {**values, 'mode': 'site'}}},
        {
            '/**': {'ros__parameters': {**values, 'mode': 'site', 'plain': 'p'}},
            f'/{NAME}': {'ros__parameters': {'mode': 'f'}},
        },
    ]


@pytest.mark.parametrize(
    ('namespace', 'name'), [(None, f'/{NAME}'), ('robot1', f'/robot1/{NAME}')]
)
def test_parameters_refuse_a_file_that_names_the_node_twice_on_foxy(
    tmp_path, monkeypatch, namespace, name
):
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults = _file(tmp_path, 'defaults', {})
    twice = _file(tmp_path, 'twice', {f'/**/{NAME}': {'mode': 'w'}, name: {'mode': 'f'}})
    with pytest.raises(ValueError, match=f'both name {name}'):
        dl.parameters(NAME, defaults, [twice], namespace=namespace)


@pytest.mark.skipif(dl.WILDCARD_SECTIONS, reason='the limit is Foxy rcl only')
def test_a_full_name_section_still_beats_later_wildcards_on_foxy(tmp_path):
    """The one Foxy limit left: rcl puts an exact full-name section over every '/**'."""
    defaults = _file(tmp_path, 'defaults', {f'/robot1/{NAME}': {'mode': 'full'}})
    site = _file(tmp_path, 'site', {f'/**/{NAME}': {'mode': 'site'}})
    params = dl.parameters(NAME, defaults, [site])
    assert _launched(params, 'robot1') == {'mode': 'full'}


@pytest.mark.parametrize('pushed', [None, 'robot1'])
@pytest.mark.parametrize('rewrite', [False, True])
def test_an_earlier_node_section_after_its_wildcard_beats_a_later_wildcard(
    tmp_path, monkeypatch, rewrite, pushed
):
    """rcl applies sections in the order their names first appear, so file order is not all."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults = _file(tmp_path, 'defaults', {})
    robot = _file(tmp_path, 'robot', {'/**': {'mode': 'a'}, f'/**/{NAME}': {'mode': 'c'}})
    site = _file(tmp_path, 'site', {'/**': {'mode': 'b', 'plain': 'b'}})
    params = dl.parameters(NAME, defaults, [robot, site])
    assert _launched(params, pushed) == {'mode': 'c', 'plain': 'b'}


@pytest.mark.parametrize('rewrite', [False, True])
def test_a_wildcard_after_the_node_section_in_one_file_wins(tmp_path, monkeypatch, rewrite):
    """In one file a '/**' written after the '/**/<node>' section is applied last."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults = _file(tmp_path, 'defaults', {f'/**/{NAME}': {'mode': 'c'}, '/**': {'mode': 'a'}})
    params = dl.parameters(NAME, defaults)
    assert _launched(params, 'robot1') == {'mode': 'a'}
