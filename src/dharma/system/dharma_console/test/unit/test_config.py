from __future__ import annotations

import os

from console_fixture import FakeEntry, provider, write_files
import pytest

from dharma_console.core.menu import search
from dharma_console.core.options import format_choice, format_value, parse_value
from dharma_console.core.params import Layers, ParamsError, parse_params, read_layer
from dharma_console.core.product import Product, ProductError, load_product, product_from
from dharma_console.core.registry import discover
from dharma_console.core.session import open_session


def session(tmp_path, **extra):
    files = write_files(tmp_path)
    product = Product(
        title='Demo',
        site_file=files['site'],
        env_file=files['env'],
        env_example=files['example'],
        layers=(files['stack'],),
        **extra,
    )
    return open_session(product, lambda pkg: files['share'], [FakeEntry('demo', provider)])


def option(s, key):
    found = s.store.option(key)
    assert found is not None, key
    return found


def test_product_paths_are_relative_to_the_file(tmp_path):
    path = tmp_path / 'console.yaml'
    path.write_text('title: Demo\nsite_file: /etc/demo/site.yaml\nlayers: [stack.yaml]\n')
    product = load_product(str(path))
    assert product.layers == (str(tmp_path / 'stack.yaml'),)
    assert product.site_file == '/etc/demo/site.yaml'
    assert product.with_overrides(site_file='', layers=('x.yaml',)).layers[-1] == 'x.yaml'


def test_product_topics_expand_variables(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_NS', 'l1w')
    data = {
        'battery_topic': '/${ROBOT_NS}/battery',
        'panels': [{'title': 'x', 'topic': '$ROBOT_NS/s', 'type': 't'}],
    }
    product = product_from(data, str(tmp_path))
    assert product.battery_topic == '/l1w/battery'
    assert product.panels[0].topic == 'l1w/s'


def test_product_rejects_unknown_keys_and_bad_panels(tmp_path):
    with pytest.raises(ProductError, match='unknown keys'):
        product_from({'site': 'x'}, str(tmp_path))
    with pytest.raises(ProductError, match='panel needs'):
        product_from({'panels': [{'title': 'x'}]}, str(tmp_path))


def test_a_broken_provider_is_reported_not_fatal(tmp_path):
    def broken():
        raise RuntimeError('import failed')

    found = [FakeEntry('demo', provider), FakeEntry('bad', broken)]
    registry = discover(lambda pkg: str(tmp_path), found)
    assert set(registry.nodes) == {'demo_node', 'other_node'}
    assert registry.problems == ('bad: import failed',)


def test_layers_flatten_files_and_prefer_the_node_section(tmp_path):
    data = parse_params(
        {'/**': {'ros__parameters': {'a': {'b': 1}}}, '/n': {'ros__parameters': {'a.b': 2}}}
    )
    assert data == {'*': {'a.b': 1}, 'n': {'a.b': 2}}
    layers = Layers([read_layer(str(tmp_path / 'missing.yaml'))])
    assert layers.lookup('n', 'a.b') is None
    with pytest.raises(ParamsError):
        parse_params({'n': {'x': 1}})


def test_a_wildcard_namespace_section_belongs_to_its_node():
    assert parse_params({'/**/n': {'ros__parameters': {'a': 1}}}) == {'n': {'a': 1}}


def test_two_sections_of_one_node_in_a_file_are_refused():
    with pytest.raises(ParamsError, match='"/\\*\\*/n" and "n" are both sections of n'):
        parse_params({'/**/n': {'ros__parameters': {'a': 1}}, 'n': {'ros__parameters': {'b': 2}}})
    with pytest.raises(ParamsError, match='both sections of n'):
        parse_params(
            {'/**/n': {'ros__parameters': {'a': 1}}, '/m20/n': {'ros__parameters': {'b': 2}}},
            namespace='m20',
        )


def test_a_site_file_with_two_sections_of_one_node_is_not_opened(tmp_path):
    files = write_files(tmp_path)
    with open(files['site'], 'w', encoding='utf-8') as f:
        f.write('/**/n:\n  ros__parameters: {a: 1}\n/m20/n:\n  ros__parameters: {b: 2}\n')
    product = Product(site_file=files['site'], namespace='m20')
    with pytest.raises(ParamsError, match='both sections of n'):
        open_session(product, lambda pkg: files['share'], [FakeEntry('demo', provider)])


def test_a_full_name_section_belongs_to_its_node_in_the_robot_namespace():
    data = parse_params(
        {
            '/m20/n': {'ros__parameters': {'a': 1}},
            '/**/m20/k': {'ros__parameters': {'b': 2}},
            '/other/n': {'ros__parameters': {'c': 3}},
            '/m20/**': {'ros__parameters': {'d': 4}},
        },
        namespace='/m20/',
    )
    assert data == {'n': {'a': 1}, 'k': {'b': 2}, '/other/n': {'c': 3}, '*': {'d': 4}}


def test_a_slashed_wildcard_section_is_the_robot_sub_node_under_a_namespace():
    data = parse_params(
        {
            '/**/front/lidar': {'ros__parameters': {'a': 1}},
            '/front/lidar': {'ros__parameters': {'b': 2}},
            '/m20/rear/lidar': {'ros__parameters': {'c': 3}},
        },
        namespace='m20',
    )
    assert data == {'front/lidar': {'a': 1}, '/front/lidar': {'b': 2}, 'rear/lidar': {'c': 3}}


def test_a_bare_section_is_not_the_node_under_a_namespace():
    data = parse_params(
        {
            'n': {'ros__parameters': {'a': 1}},
            '/k': {'ros__parameters': {'b': 2}},
            '/m20/n': {'ros__parameters': {'c': 3}},
        },
        namespace='m20',
    )
    assert data == {'/n': {'a': 1}, '/k': {'b': 2}, 'n': {'c': 3}}


def test_the_session_reports_a_bare_section_under_a_namespace(tmp_path):
    files = write_files(tmp_path)
    with open(files['stack'], encoding='utf-8') as f:
        stack = f.read().replace('demo_node:', '/demo_node:', 1)
    with open(files['stack'], 'w', encoding='utf-8') as f:
        f.write(stack)
    product = Product(site_file=files['site'], layers=(files['stack'],), namespace='m20')
    s = open_session(product, lambda pkg: files['share'], [FakeEntry('demo', provider)])
    rate = option(s, 'demo_node:rate_hz')
    assert (s.store.value(rate), s.store.source(rate)) == (10.0, 'default')
    for path, key in ((files['stack'], '/demo_node'), (files['site'], 'demo_node')):
        assert (
            f'{path}: section "{key}" is not applied: ROS reads it as /demo_node, '
            'not /m20/demo_node; key it /**/demo_node'
        ) in s.problems
    s.store.set(rate, 25.0)
    assert s.site_text().endswith('/**/demo_node:\n  ros__parameters:\n    rate_hz: 25.0\n')


def test_nodes_of_one_name_in_other_namespaces_stay_apart():
    data = parse_params(
        {
            '/front/lidar': {'ros__parameters': {'frame': 'f'}},
            '/rear/lidar': {'ros__parameters': {'frame': 'r'}},
            '/m20/**': {'ros__parameters': {'d': 4}},
        }
    )
    assert data == {
        'front/lidar': {'frame': 'f'},
        'rear/lidar': {'frame': 'r'},
        'm20/**': {'d': 4},
    }


def test_the_session_reads_and_edits_sections_under_the_robot_namespace(tmp_path):
    files = write_files(tmp_path)
    with open(files['site'], 'w', encoding='utf-8') as f:
        f.write('/m20/demo_node:\n  ros__parameters:\n    rate_hz: 20.0\n')
    product = Product(site_file=files['site'], layers=(files['stack'],), namespace='m20')
    s = open_session(product, lambda pkg: files['share'], [FakeEntry('demo', provider)])
    rate = option(s, 'demo_node:rate_hz')
    assert (s.store.value(rate), s.store.source(rate)) == (20.0, 'site')
    s.store.set(rate, 25.0)
    assert s.site_text() == '/m20/demo_node:\n  ros__parameters:\n    rate_hz: 25.0\n'
    s.committed(s.site_text())
    s.store.reset(rate)
    assert s.site_text() == ''


def test_values_come_from_the_highest_layer(tmp_path):
    s = session(tmp_path)
    count, clearance = option(s, 'demo_node:count'), option(s, 'demo_node:path_shift.clearance')
    assert s.store.inherited(count) == (4, 'demo.yaml')
    assert s.store.value(clearance) == 0.05
    assert s.store.source(clearance) == 'stack.txt'
    rate = option(s, 'demo_node:rate_hz')
    assert (s.store.value(rate), s.store.source(rate)) == (20.0, 'site')
    assert s.store.value(option(s, 'demo_node:enabled')) is True


def test_unregistered_parameters_become_raw_options(tmp_path):
    s = session(tmp_path)
    raw = option(s, 'fastlio_mapping_node:mapping.extrinsic_est_en')
    assert raw.raw and raw.kind == 'bool'
    assert option(s, 'demo_node:hooks.sit').kind == 'list'
    assert 'robot.base_height' not in {o.name for o in s.store.nodes['demo_node']}


def test_edits_validate_and_reset(tmp_path):
    s = session(tmp_path)
    rate, count = option(s, 'demo_node:rate_hz'), option(s, 'demo_node:count')
    assert 'above' in s.store.set(rate, 99.0)
    assert s.store.set(count, 7) is None
    assert s.store.set(count, 4) is None  # the inherited value: no edit
    assert 'demo_node:count' not in s.store.pending
    s.store.reset(rate)
    change = s.store.changes()[0]
    assert change.remove and change.old == 20.0
    assert s.store.value(rate) == 10.0


def test_cross_field_problems_block_saving(tmp_path):
    s = session(tmp_path)
    assert s.store.set(option(s, 'demo_node:path_shift.centre_room'), 0.01) is None
    assert s.store.problems() == ['demo_node: path_shift.centre_room below clearance']


def test_a_problem_the_saved_values_already_have_does_not_block_other_edits(tmp_path):
    s = session(tmp_path)
    assert s.store.set(option(s, 'demo_node:path_shift.centre_room'), 0.01) is None
    s.store.commit()  # saved with the problem, as a derived value left empty would be
    assert s.store.set(option(s, 'demo_node:count'), 7) is None
    assert s.store.problems() == []


def test_parse_value_by_kind(tmp_path):
    s = session(tmp_path)
    names, rate = option(s, 'demo_node:names'), option(s, 'demo_node:rate_hz')
    assert parse_value(names, 'a, b ,c') == (('a', 'b', 'c'), None)
    assert parse_value(rate, '12') == (12.0, None)
    assert parse_value(rate, 'fast')[1]
    assert parse_value(option(s, 'demo_node:mode'), 'vfh') == ('vfh', None)
    assert format_value(('a', '')) == '[a, ""]'
    assert [format_choice(c) for c in ('', 'pid')] == ['""', 'pid']  # an empty choice is visible
    assert format_value(0.1) == '0.1'


def test_menu_groups_sections_and_search(tmp_path):
    s = session(tmp_path)
    labels = [item.label for item in s.menu.items]
    assert labels == ['Navigation', 'Perception', 'Launch options (env.txt)', 'Other nodes']
    node = s.menu.items[0].menu.items[0].menu
    assert [i.label for i in node.items][:6] == [
        'enabled',
        'mode',
        'rate_hz',
        'count',
        'names',
        'path_shift',
    ]
    assert [i.label for i in search(s.menu, 'beside').items] == ['demo_node: path_shift.clearance']
    assert [i.label for i in search(s.menu, 'sites').items] == ['SITES_DIR']


def test_hidden_nodes_are_left_out(tmp_path):
    s = session(tmp_path, hide=('other_node', 'fastlio_mapping_node'))
    assert set(s.store.nodes) == {'demo_node'}


def test_site_text_applies_edits_and_keeps_comments(tmp_path):
    s = session(tmp_path)
    s.store.set(option(s, 'demo_node:count'), 6)
    s.store.reset(option(s, 'demo_node:rate_hz'))
    text = s.site_text()
    assert '# the site file' in text
    assert 'count: 6' in text
    assert 'rate_hz' not in text
    assert 'hooks.sit: [""]' in text
    s.committed(text)
    assert not s.dirty()
    assert s.store.source(option(s, 'demo_node:count')) == 'site'


def test_on_foxy_a_wildcard_section_is_not_the_node():
    data = parse_params(
        {
            '/**/n': {'ros__parameters': {'a': 1}},
            '/m20/k': {'ros__parameters': {'b': 2}},
            '/**': {'ros__parameters': {'c': 3}},
        },
        namespace='m20',
        wildcard=False,
    )
    assert data == {'/**/n': {'a': 1}, 'k': {'b': 2}, '*': {'c': 3}}
    plain = {'/**/n': {'ros__parameters': {'a': 1}}, 'n': {'ros__parameters': {'b': 2}}}
    assert parse_params(plain, wildcard=False) == {'/**/n': {'a': 1}, 'n': {'b': 2}}


def test_on_foxy_the_session_keys_new_sections_by_the_full_name(tmp_path):
    files = write_files(tmp_path)
    with open(files['site'], 'w', encoding='utf-8') as f:
        f.write('/**/demo_node:\n  ros__parameters:\n    rate_hz: 20.0\n')
    defaults = os.path.join(files['share'], 'config', 'demo.yaml')
    with open(defaults, 'w', encoding='utf-8') as f:
        f.write('/**/demo_node:\n  ros__parameters:\n    count: 5\n')
    product = Product(site_file=files['site'], layers=(files['stack'],), namespace='m20')
    found = [FakeEntry('demo', provider)]
    s = open_session(product, lambda pkg: files['share'], found, wildcard=False)
    rate, count = option(s, 'demo_node:rate_hz'), option(s, 'demo_node:count')
    assert (s.store.value(rate), s.store.source(rate)) == (10.0, 'default')
    assert s.store.value(count) == 5  # the launch helper rewrites the package defaults on Foxy
    assert (
        f'{files["site"]}: section "/**/demo_node" is not applied: Foxy matches a section only '
        'by /** or by the full name; key it /m20/demo_node'
    ) in s.problems
    assert (
        f'{files["stack"]}: section "demo_node" is not applied: ROS reads it as /demo_node, '
        'not /m20/demo_node; key it /m20/demo_node'
    ) in s.problems
    s.store.set(rate, 25.0)
    assert '/m20/demo_node:\n  ros__parameters:\n    rate_hz: 25.0\n' in s.site_text()


def test_menuconfig_follows_the_distro_of_the_launch_helper(monkeypatch):
    from dharma_console import cli
    from dharma_utils.ros import launch

    monkeypatch.setattr(launch, 'WILDCARD_SECTIONS', False)
    assert cli.wildcard_sections() is False
    monkeypatch.setattr(launch, 'WILDCARD_SECTIONS', True)
    assert cli.wildcard_sections() is True
