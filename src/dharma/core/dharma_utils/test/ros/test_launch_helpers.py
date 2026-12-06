from __future__ import annotations

from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
import pytest
import rclpy
import yaml

from dharma_utils.ros import compat
from dharma_utils.ros import launch as dl


def _texts(action) -> list:
    """Return the literal parts of a process command line."""
    return [s.text for part in action.cmd for s in part if isinstance(s, TextSubstitution)]


def test_node_with_ros_arguments_and_respawn():
    node = dl.node(
        package='demo_nodes_py',
        executable='talker',
        name='talker',
        respawn=True,
        respawn_delay=2,
        ros_arguments=['--log-level', 'debug'],
        arguments=['extra'],
        output='screen',
    )
    assert isinstance(node, Node)
    texts = _texts(node)
    assert 'extra' in texts and '--log-level' in texts and 'debug' in texts
    if dl.RESPAWN:
        assert getattr(node, '_ExecuteLocal__respawn', True) is True


def test_node_without_options_and_substituted_respawn():
    plain = dl.node(package='demo_nodes_py', executable='talker')
    assert '--log-level' not in _texts(plain)
    assert isinstance(dl.node(package='p', executable='e', respawn=LaunchConfiguration('r')), Node)


def test_feature_flags_match_the_installed_launch():
    assert dl._accepts(Node, 'respawn') == dl.RESPAWN
    assert dl._accepts(Node, 'ros_arguments') == dl.ROS_ARGUMENTS
    assert dl._accepts(GroupAction, 'forwarding') == dl.FORWARDING
    assert dl._accepts(Node, 'package') and not dl._accepts(Node, 'no_such_argument')


def test_group_without_forwarding():
    group = dl.group([dl.node(package='p', executable='e')], forwarding=False)
    assert isinstance(group, GroupAction)


def _effective(parameters: list, name: str, names: tuple, namespace=None) -> dict:
    """Return the values rcl gives the node for a launch ``parameters`` list (real launch_ros)."""
    action = Node(
        package='p', executable='e', name=name, namespace=namespace, parameters=parameters
    )
    action._perform_substitutions(LaunchContext())  # writes the dicts as launch_ros does
    texts = _texts(action)
    files = [texts[i + 1] for i, text in enumerate(texts) if text == '--params-file']
    args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            name,
            namespace=namespace or '',
            cli_args=args,
            automatically_declare_parameters_from_overrides=True,
        )
        values = {n: probe.get_parameter(n).value for n in names if probe.has_parameter(n)}
        probe.destroy_node()
        return values
    finally:
        compat.try_shutdown()


def _defaults(tmp_path: Path, node: str) -> str:
    path = tmp_path / 'defaults.yaml'
    section = {'mode': 'default', 'rate': 1.0, 'kept': 'd', 'names': ['x']}
    path.write_text(yaml.safe_dump({node: {'ros__parameters': section}}))
    return str(path)


def test_node_overrides_win_over_the_defaults_file(tmp_path):
    """Foxy applies the node's section over /** entries: the overrides are written there too."""
    defaults = _defaults(tmp_path, 'overrides_probe')
    extra = dl.node_overrides('overrides_probe', {'mode': 'set', 'rate': 5.0, 'names': ('a', 'b')})
    names = ('mode', 'rate', 'kept', 'names')
    values = _effective([defaults, *extra], 'overrides_probe', names)
    assert values == {'mode': 'set', 'rate': 5.0, 'kept': 'd', 'names': ['a', 'b']}


def test_node_overrides_reach_a_namespaced_node(tmp_path):
    """In a namespace the node's section does not match; the dict entry still applies."""
    defaults = _defaults(tmp_path, 'overrides_ns_probe')
    extra = dl.node_overrides('overrides_ns_probe', {'mode': 'set'})
    values = _effective([defaults, *extra], 'overrides_ns_probe', ('mode',), namespace='ns_probe')
    assert values == {'mode': 'set'}


def test_node_overrides_without_values_and_file_contents():
    assert dl.node_overrides('n', {}) == []
    path, values = dl.node_overrides('n', {'list': (1, 2), 'nested': {'a': (0.5,)}})
    assert values == {'list': [1, 2], 'nested': {'a': [0.5]}}
    assert yaml.safe_load(Path(path).read_text()) == {'n': {'ros__parameters': values}}
    Path(path).unlink()


@pytest.mark.parametrize('word', ['true', 'True', ' TRUE ', '1', 'yes', 'Yes', 'on', 'ON', True])
def test_boolean_reads_every_true_word(word):
    assert dl.boolean(word) is True


@pytest.mark.parametrize('word', ['false', 'False', '0', 'no', 'off', ' OFF ', '', '  ', False])
def test_boolean_reads_every_false_word_and_an_empty_argument(word):
    assert dl.boolean(word) is False


def test_boolean_rejects_a_word_that_is_neither():
    with pytest.raises(ValueError, match="rviz: 'ture' is not a boolean"):
        dl.boolean('ture', 'rviz')


def test_sim_time_is_set_by_a_non_empty_argument_only():
    assert dl.sim_time('') == {}
    assert dl.sim_time('  ') == {}
    for word in ('true', '1', 'yes', 'on', 'TRUE', ' On '):
        assert dl.sim_time(word) == {'use_sim_time': True}, word
    for word in ('false', '0', 'no', 'off', 'False'):
        assert dl.sim_time(word) == {'use_sim_time': False}, word
    with pytest.raises(ValueError, match="use_sim_time: 'sim' is not a boolean"):
        dl.sim_time('sim')


def test_parameter_files_skip_empty_and_repeated_arguments(tmp_path, monkeypatch):
    defaults = _defaults(tmp_path, 'n')
    robot = tmp_path / 'robot.yaml'
    robot.write_text('{}')
    files = dl.parameter_files(defaults, ['', f' {robot} ', defaults, str(robot), '  '])
    assert files == [defaults, str(robot)]
    assert dl.parameter_files(defaults) == [defaults]
    monkeypatch.setenv('HOME', str(tmp_path))
    assert dl.parameter_files(defaults, ['~/robot.yaml']) == [defaults, str(robot)]


def test_parameter_files_fail_on_a_set_file_that_is_missing(tmp_path):
    missing = tmp_path / 'missing.yaml'
    with pytest.raises(FileNotFoundError, match=r'missing\.yaml does not exist'):
        dl.parameter_files(_defaults(tmp_path, 'n'), [str(missing)])


def test_parameters_are_defaults_then_files_then_launch_arguments(tmp_path):
    """use_sim_time:=1 reaches the node as True, and an empty argument overrides nothing."""
    name = 'parameters_probe'
    defaults = _defaults(tmp_path, name)
    site = tmp_path / 'site.yaml'
    site.write_text(yaml.safe_dump({name: {'ros__parameters': {'rate': 2.0, 'mode': 'site'}}}))
    extra = {'mode': ' set ', 'kept': '', 'names': None}
    params = dl.parameters(name, defaults, ['', str(site)], extra, use_sim_time='1')
    assert params[:2] == [defaults, str(site)]
    names = ('mode', 'rate', 'kept', 'names', 'use_sim_time')
    assert _effective(params, name, names) == {
        'mode': 'set', 'rate': 2.0, 'kept': 'd', 'names': ['x'], 'use_sim_time': True,
    }  # fmt: skip


def test_parameters_leave_sim_time_to_the_files_when_the_argument_is_empty(tmp_path):
    name = 'sim_time_probe'
    defaults = tmp_path / 'sim.yaml'
    defaults.write_text(yaml.safe_dump({name: {'ros__parameters': {'use_sim_time': True}}}))
    assert dl.parameters(name, str(defaults)) == [str(defaults)]
    off = dl.parameters(name, str(defaults), use_sim_time='off')
    assert _effective([str(defaults)], name, ('use_sim_time',)) == {'use_sim_time': True}
    assert _effective(off, name, ('use_sim_time',)) == {'use_sim_time': False}


def test_full_name_joins_namespace_and_node():
    assert dl.full_name('odom') == '/odom'
    assert dl.full_name('odom', '/') == '/odom'
    assert dl.full_name('odom', 'robot1') == '/robot1/odom'
    assert dl.full_name('odom', '/robot1/') == '/robot1/odom'
    assert dl.full_name('odom', '/a/b') == '/a/b/odom'


def test_node_namespace_follows_the_pushed_namespace():
    context = LaunchContext()
    assert dl.node_namespace(context) == ''
    assert dl.node_namespace(context, 'arm') == '/arm'
    context.launch_configurations['ros_namespace'] = '/robot1'
    assert dl.node_namespace(context) == '/robot1'
    assert dl.node_namespace(context, 'arm') == '/robot1/arm'
    assert dl.node_namespace(context, '/other') == '/other'


def _sections(tmp_path: Path) -> str:
    path = tmp_path / 'wild.yaml'
    path.write_text(
        '/**:\n  ros__parameters: {shared: 1}\n'
        '/**/odom:\n  ros__parameters: {rate: 2.0, names: [a, b]}\n'
        '/robot2/odom:\n  ros__parameters: {rate: 9.0}\n'
        '/**/mapper:\n  ros__parameters: {mode: slam, nested: {k: v}}\n'
    )
    return str(path)


@pytest.mark.parametrize(
    ('namespace', 'prefix'),
    [('', ''), ('/', ''), ('robot1', '/robot1'), ('/robot1', '/robot1')],
)
def test_defaults_file_names_each_wildcard_section_on_foxy(
    tmp_path, monkeypatch, namespace, prefix
):
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    source = _sections(tmp_path)
    rewritten = dl.defaults_file(source, namespace)
    assert rewritten != source
    data = yaml.safe_load(Path(rewritten).read_text())
    assert list(data) == ['/**', f'{prefix}/odom', '/robot2/odom', f'{prefix}/mapper']
    original = yaml.safe_load(Path(source).read_text())
    assert list(data.values()) == list(original.values())
    Path(rewritten).unlink()


def test_defaults_file_is_unchanged_where_wildcards_match_or_none_are_used(tmp_path, monkeypatch):
    source = _sections(tmp_path)
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', True)
    assert dl.defaults_file(source, 'robot1') == source
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    plain = _defaults(tmp_path, 'odom')
    assert dl.defaults_file(plain, 'robot1') == plain


def test_defaults_file_refuses_a_section_named_twice(tmp_path, monkeypatch):
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    path = tmp_path / 'twice.yaml'
    path.write_text(yaml.safe_dump({'/**/odom': {}, '/robot1/odom': {}}))
    with pytest.raises(ValueError, match=r"'/\*\*/odom' and '/robot1/odom'"):
        dl.defaults_file(str(path), 'robot1')


def test_wildcard_sections_match_from_galactic_on():
    old = compat.DISTRO in ('dashing', 'eloquent', 'foxy') or (
        not compat.DISTRO and not dl.RESPAWN
    )
    assert dl.WILDCARD_SECTIONS is not old


@pytest.mark.parametrize(
    ('distro', 'respawn', 'expected'),
    [('foxy', True, False), ('humble', False, True), ('', False, False), ('', True, True)],
)
def test_wildcard_sections_without_ros_distro_follow_the_installed_launch(
    distro, respawn, expected
):
    """An unset ROS_DISTRO (systemd, cron) falls back to feature detection, never to Galactic+."""
    assert dl._wildcard_sections(distro, respawn) is expected


def _wildcard_defaults(tmp_path: Path, node: str) -> str:
    path = tmp_path / 'wildcard.yaml'
    section = {'mode': 'default', 'kept': 'd'}
    path.write_text(yaml.safe_dump({f'/**/{node}': {'ros__parameters': section}}))
    return str(path)


@pytest.mark.parametrize('rewrite', [False, True])
def test_a_namespaced_node_reads_a_wildcard_default(tmp_path, monkeypatch, rewrite):
    """Through defaults_file the '/**/<node>' section reaches /robot1/<node> on every distro."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'wildcard_probe'
    defaults = dl.defaults_file(_wildcard_defaults(tmp_path, name), 'robot1')
    values = _effective([defaults], name, ('mode', 'kept'), namespace='robot1')
    assert values == {'mode': 'default', 'kept': 'd'}


@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_in_a_namespace_put_overrides_over_wildcard_defaults(
    tmp_path, monkeypatch, rewrite
):
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'wildcard_overrides_probe'
    defaults = _wildcard_defaults(tmp_path, name)
    params = dl.parameters(name, defaults, overrides={'mode': 'set'}, namespace='robot1')
    values = _effective(params, name, ('mode', 'kept'), namespace='robot1')
    assert values == {'mode': 'set', 'kept': 'd'}


def test_parameters_without_a_namespace_name_each_wildcard_section_on_foxy(tmp_path, monkeypatch):
    """Without namespace= Foxy still gets the '/**/<node>' section under '/<node>'."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'wildcard_root_probe'
    params = dl.parameters(name, _wildcard_defaults(tmp_path, name), overrides={'mode': 'set'})
    assert list(yaml.safe_load(Path(params[0]).read_text())) == [f'/{name}']
    assert _effective(params, name, ('mode', 'kept')) == {'mode': 'set', 'kept': 'd'}


def _site_file(tmp_path: Path, stem: str, sections: dict) -> str:
    path = tmp_path / f'{stem}.yaml'
    path.write_text(yaml.safe_dump({k: {'ros__parameters': v} for k, v in sections.items()}))
    return str(path)


@pytest.mark.parametrize('namespace', [None, 'robot1'])
@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_name_wildcard_sections_of_robot_and_site_files_too(
    tmp_path, monkeypatch, rewrite, namespace
):
    """A '/**/<node>' section of a set file reaches the node on Foxy; a later file still wins."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'wildcard_site_probe'
    wild = f'/**/{name}'
    defaults = _site_file(tmp_path, 'defaults', {wild: {'mode': 'd', 'robot': 'd', 'kept': 'd'}})
    robot = _site_file(tmp_path, 'robot', {wild: {'mode': 'robot', 'robot': 'robot'}})
    site = _site_file(tmp_path, 'site', {wild: {'mode': 'site'}})
    params = dl.parameters(name, defaults, [robot, site], namespace=namespace)
    values = _effective(params, name, ('mode', 'robot', 'kept'), namespace=namespace)
    assert values == {'mode': 'site', 'robot': 'robot', 'kept': 'd'}


def test_parameters_put_a_wildcard_site_section_over_a_full_name_on_foxy(tmp_path, monkeypatch):
    """On Foxy a later '/**/<node>' file beats an earlier file that names the node in full."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'wildcard_order_probe'
    defaults = _site_file(tmp_path, 'defaults', {f'/{name}': {'mode': 'd', 'kept': 'd'}})
    site = _site_file(tmp_path, 'site', {f'/**/{name}': {'mode': 'site'}})
    params = dl.parameters(name, defaults, [site], {'kept': 'set'})
    assert params[0] == defaults and params[1] != site
    assert list(yaml.safe_load(Path(params[1]).read_text())) == [f'/{name}']
    assert _effective(params, name, ('mode', 'kept')) == {'mode': 'site', 'kept': 'set'}


@pytest.mark.parametrize('earlier', ['wildcard', 'full'])
@pytest.mark.parametrize('namespace', [None, 'robot1'])
@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_put_a_later_plain_wildcard_file_over_an_earlier_node_section(
    tmp_path, monkeypatch, rewrite, namespace, earlier
):
    """A later file's '/**' beats an earlier node section; the YAML check runs on every distro."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'plain_order_probe'
    key = f'/**/{name}' if earlier == 'wildcard' else dl.full_name(name, namespace or '')
    defaults = _site_file(tmp_path, 'defaults', {key: {'mode': 'd', 'kept': 'd'}})
    robot = _site_file(tmp_path, 'robot', {key: {'mode': 'robot', 'robot': 'robot'}})
    site = _site_file(tmp_path, 'site', {'/**': {'mode': 'site'}})
    params = dl.parameters(name, defaults, [robot, site], namespace=namespace)
    if rewrite:
        sections = yaml.safe_load(Path(params[2]).read_text())
        node_section = sections[dl.full_name(name, namespace or '')]['ros__parameters']
        assert node_section == {'mode': 'site'}
        assert (next(iter(sections)) == '/**') == ('/**' in sections) == (namespace is None)
    values = _effective(params, name, ('mode', 'robot', 'kept'), namespace=namespace)
    assert values == {'mode': 'site', 'robot': 'robot', 'kept': 'd'}


@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_put_a_file_node_section_over_its_own_wildcard(tmp_path, monkeypatch, rewrite):
    """Inside one file the node's own section beats '/**'; an earlier file loses to both."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'own_section_probe'
    defaults = _site_file(tmp_path, 'defaults', {f'/{name}': {'mode': 'd', 'kept': 'd'}})
    site = _site_file(
        tmp_path, 'site', {f'/**/{name}': {'mode': 'node'}, '/**': {'mode': 'all', 'kept': 'all'}}
    )
    # only real Foxy puts a node section over a kept '/**': the forced rewrite names the root
    params = dl.parameters(name, defaults, [site], namespace='' if rewrite else None)
    assert _effective(params, name, ('mode', 'kept')) == {'mode': 'node', 'kept': 'all'}


def test_parameters_refuse_a_set_file_that_names_the_node_twice_on_foxy(tmp_path, monkeypatch):
    """A set file with '/**/<node>' and the same full name raises, as the defaults file does."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    defaults = _site_file(tmp_path, 'defaults', {'/odom': {'mode': 'd'}})
    site = _site_file(
        tmp_path, 'site', {'/**/odom': {'mode': 'a'}, '/robot1/odom': {'mode': 'b'}, '/**': {}}
    )
    with pytest.raises(ValueError, match=r"'/\*\*/odom' and '/robot1/odom'"):
        dl.parameters('odom', defaults, [site], namespace='robot1')


@pytest.mark.parametrize('rewrite', [False, True])
def test_parameters_keep_plain_wildcards_for_a_pushed_node(tmp_path, monkeypatch, rewrite):
    """Without namespace= a file's '/**' still reaches a node pushed into a namespace."""
    if rewrite:
        monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    name = 'pushed_plain_probe'
    defaults = _site_file(tmp_path, 'defaults', {'/**': {'mode': 'd', 'kept': 'd'}})
    robot = _site_file(tmp_path, 'robot', {'/**': {'mode': 'robot'}})
    values = _effective(dl.parameters(name, defaults, [robot]), name, ('mode', 'kept'), 'robot1')
    assert values == {'mode': 'robot', 'kept': 'd'}
