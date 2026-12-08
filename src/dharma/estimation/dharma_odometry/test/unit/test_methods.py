"""The odometry method registry: descriptor validation, discovery entries and lookup."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from dharma_odometry import methods as registry
from dharma_odometry.methods import MethodError

ROOT = Path(__file__).resolve().parents[2]
SHIPPED = registry.resource_lines((ROOT / 'resource' / 'methods' / 'dharma_odometry').read_text())


def shipped() -> dict:
    """Return the methods dharma_odometry registers, read from the source tree."""
    return registry.load([('dharma_odometry', str(ROOT), line) for line in SHIPPED])


def estimator(**values) -> dict:
    """Return a valid estimator section with values replaced."""
    base = {
        'package': 'my_lio',
        'executable': 'my_lio_node',
        'node': 'my_lio_node',
        'params_file': 'config/my_lio.yaml',
    }
    return {**base, **values}


def parse(data, name: str = 'my_lio'):
    return registry.parse(name, data, f'/share/{name}.yaml', 'my_pkg', '/share')


def write(share: Path, name: str, data) -> Path:
    path = share / f'{name}.yaml'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data))
    return path


def test_shipped_methods_keep_fast_lio_and_external():
    found = shipped()
    assert list(found) == ['external', 'fast_lio']
    assert found['external'].estimator is None and not found['external'].preset
    spec = found['fast_lio'].estimator
    assert (spec.package, spec.executable, spec.node) == (
        'fast_lio',
        'fastlio_mapping',
        'fastlio_mapping_node',
    )
    assert spec.params_file == str(ROOT / 'config' / 'estimators' / 'fast_lio.yaml')
    assert (spec.params_argument, spec.save_map_parameter) == (
        'fast_lio_params_file',
        'pcd_save.pcd_save_en',
    )
    assert spec.remappings == ()
    assert found['fast_lio'].preset_path() == str(ROOT / 'config' / 'presets' / 'fast_lio.yaml')


def test_fast_lio_publishes_what_its_preset_writes():
    preset = yaml.safe_load((ROOT / 'config' / 'presets' / 'fast_lio.yaml').read_text())
    described = preset['/**']['ros__parameters']['robot']['odometry']
    publishes = shipped()['fast_lio'].publishes
    assert set(publishes) == set(registry.PUBLISHES_KEYS)
    assert publishes == {k: described[k] for k in publishes}


def test_a_descriptor_without_an_estimator_starts_nothing():
    method = parse({'description': 'mine'})
    assert method.estimator is None and method.description == 'mine'
    assert parse(None).estimator is None  # an empty file


def test_relative_paths_are_in_the_share_and_remappings_are_pairs():
    method = parse({'estimator': estimator(remappings={'b': '/y', 'a': '/x'}), 'preset': 'p.yaml'})
    assert method.estimator.params_file == '/share/config/my_lio.yaml'
    assert method.estimator.remappings == (('a', '/x'), ('b', '/y'))
    assert method.preset_path() == '/share/p.yaml'
    assert parse({'estimator': estimator(params_file='/abs/f.yaml')}).estimator.params_file == (
        '/abs/f.yaml'
    )


@pytest.mark.parametrize(
    ('data', 'match'),
    [
        ([], 'mapping'),
        ({'estimater': {}}, 'unknown keys estimater'),
        ({'estimator': 'fast_lio'}, 'estimator must be a mapping'),
        ({'estimator': {'package': 'x'}}, 'set executable, node, params_file'),
        ({'estimator': estimator(node='my-node')}, 'node .* is not a valid name'),
        ({'estimator': estimator(params_argument='a b')}, 'params_argument'),
        ({'estimator': estimator(executable='')}, 'executable must be a non-empty string'),
        ({'estimator': estimator(remappings=['a:=b'])}, 'remappings must be a mapping'),
        ({'estimator': estimator(colour='red')}, 'unknown keys colour'),
        ({'publishes': {'odom': '/o'}}, 'unknown keys odom'),
        ({'publishes': ['/o']}, 'publishes must be a mapping'),
        ({'publishes': {'topic': ''}}, 'publishes.topic'),
        ({'preset': '/abs/preset.yaml'}, 'preset must be relative'),
    ],
)
def test_invalid_descriptors_name_the_file_and_the_gap(data, match):
    with pytest.raises(MethodError, match=match) as error:
        parse(data)
    assert '/share/my_lio.yaml' in str(error.value)


@pytest.mark.parametrize('name', ['FastLio', '1lio', 'my-lio'])
def test_a_method_name_is_a_lowercase_identifier(name):
    with pytest.raises(MethodError, match='name must match'):
        parse({}, name)


def test_files_the_descriptor_names_must_exist(tmp_path):
    write(tmp_path, 'my_lio', {'estimator': estimator()})
    with pytest.raises(MethodError, match=r'params_file .*config/my_lio\.yaml is missing'):
        registry.load([('my_pkg', str(tmp_path), 'my_lio.yaml')])
    write(tmp_path, 'my_lio', {'preset': 'presets/my_lio.yaml'})
    with pytest.raises(MethodError, match=r'preset .*presets/my_lio\.yaml is missing'):
        registry.load([('my_pkg', str(tmp_path), 'my_lio.yaml')])


def test_publishes_must_agree_with_the_preset(tmp_path):
    preset = {'/**': {'ros__parameters': {'robot': {'odometry': {'topic': '/a'}}}}}
    write(tmp_path / 'presets', 'my_lio', preset)
    write(tmp_path, 'my_lio', {'preset': 'presets/my_lio.yaml', 'publishes': {'topic': '/b'}})
    with pytest.raises(MethodError, match=r'publishes\.topic is /b, the preset says /a'):
        registry.load([('my_pkg', str(tmp_path), 'my_lio.yaml')])
    preset['preset'] = {'ros__parameters': {'node': 'other_node'}}
    write(tmp_path / 'presets', 'my_lio', preset)
    write(tmp_path, 'my_lio', {'preset': 'presets/my_lio.yaml'})
    with pytest.raises(MethodError, match='the preset names node other_node, the estimator None'):
        registry.load([('my_pkg', str(tmp_path), 'my_lio.yaml')])


def test_a_directory_entry_registers_every_descriptor(tmp_path):
    write(tmp_path / 'methods', 'b_lio', {})
    write(tmp_path / 'methods', 'a_lio', {})
    (tmp_path / 'methods' / 'notes.txt').write_text('not a descriptor')
    found = registry.load([('my_pkg', str(tmp_path), 'methods')])
    assert list(found) == ['a_lio', 'b_lio']
    assert found['a_lio'].package == 'my_pkg'
    with pytest.raises(MethodError, match='nowhere does not exist'):
        registry.load([('my_pkg', str(tmp_path), 'nowhere')])


def test_a_name_registered_twice_fails(tmp_path):
    write(tmp_path / 'one', 'my_lio', {})
    write(tmp_path / 'two', 'my_lio', {})
    entries = [('one', str(tmp_path / 'one'), 'my_lio.yaml'), ('two', str(tmp_path), 'two')]
    with pytest.raises(MethodError, match=r'my_lio is registered twice: .*one/my_lio\.yaml and'):
        registry.load(entries)


def test_a_broken_yaml_file_is_named(tmp_path):
    (tmp_path / 'my_lio.yaml').write_text('estimator: [\n')
    with pytest.raises(MethodError, match=r'my_lio \(.*my_lio.yaml\)'):
        registry.load([('my_pkg', str(tmp_path), 'my_lio.yaml')])


def test_resource_lines_skip_comments_and_blanks():
    assert registry.resource_lines('# methods\n\nconfig/methods  # all\n a.yaml\n') == [
        'config/methods',
        'a.yaml',
    ]


def test_lookup_lists_the_registered_methods():
    found = shipped()
    assert registry.lookup('fast_lio', found) is found['fast_lio']
    with pytest.raises(MethodError, match=r"odometry:='lio_sam' .*registered: external, fast_lio"):
        registry.lookup('lio_sam', found, 'odometry')
    with pytest.raises(MethodError, match='registered: none'):
        registry.lookup('x', {})


def test_discover_reads_the_index_once_per_prefix_path(monkeypatch, tmp_path):
    from ament_index_python import resources

    reads = []
    monkeypatch.setattr(resources, 'get_resources', lambda kind: reads.append(kind) or {})
    registry._discover.cache_clear()
    try:
        monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))
        assert registry.discover() == {}
        registry.discover()['x'] = None  # a copy: the cache stays as read
        assert registry.discover() == {}
        assert len(reads) == 1
        monkeypatch.setenv('AMENT_PREFIX_PATH', f'{tmp_path}:/opt/other')
        registry.discover()
        assert len(reads) == 2  # another prefix path is read again
    finally:
        registry._discover.cache_clear()
