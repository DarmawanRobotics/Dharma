"""Node sections keyed '<node>', '/<node>' or '/**/<node>' count as one node (no ROS)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

from dharma_bringup import bringup, params, testing
from dharma_utils.config import param


@dataclass(frozen=True)
class Goal:
    distance: float = param(0.75, unit='m')


def write(path: Path, data) -> str:
    path.write_text(yaml.safe_dump(data))
    return str(path)


def test_node_name():
    assert params.node_name('/**/planner_node') == 'planner_node'
    assert params.node_name('/planner_node') == 'planner_node'
    assert params.node_name('planner_node') == 'planner_node'
    for kept in ('/**', '/**/ns/x', '/ns/x'):  # namespaced keys are no bare node name
        assert params.node_name(kept) == kept


def test_node_sections_merge_in_order():
    data = {
        'grid_mapper_node': {'ros__parameters': {'a': 1, 'b': 1}},
        '/**/grid_mapper_node': {'ros__parameters': {'b': 2}},
        '/**': {'ros__parameters': {'c': 3}},
    }
    assert params.node_sections(data) == {
        'grid_mapper_node': {'ros__parameters': {'a': 1, 'b': 2}},
        '/**': {'ros__parameters': {'c': 3}},
    }


def test_dotted_and_nested_names_merge_as_one_parameter():
    # rcl reads 'goal.distance' and 'goal: {distance}' as one parameter: one entry, the last wins.
    data = {
        'docking_node': {'ros__parameters': {'goal': {'distance': 1.0}, 'hooks.engage': ['a']}},
        '/**/docking_node': {'ros__parameters': {'goal.distance': 0.75, 'goal.yaw': 0.1}},
        '/docking_node': {'ros__parameters': {'goal': {'distance': 0.6}}},
    }
    assert params.node_sections(data) == {
        'docking_node': {
            'ros__parameters': {
                'goal': {'distance': 0.6, 'yaw': 0.1},
                'hooks': {'engage': ['a']},
            }
        }
    }


def test_files_merge_and_check_by_node(tmp_path):
    # H10: package defaults and product files may key a node '/**/<node>' or '/<node>'.
    first = write(tmp_path / 'a.yaml', {'grid_mapper_node': {'ros__parameters': {'a': 1, 'b': 1}}})
    second = write(tmp_path / 'b.yaml', {'/grid_mapper_node': {'ros__parameters': {'b': 2}}})
    merged = bringup.merge_files([first, second])
    assert merged == {'grid_mapper_node': {'ros__parameters': {'a': 1, 'b': 2}}}
    wildcard = {'/**/grid_mapper_node': {'ros__parameters': {}}}
    assert bringup.unknown_sections(wildcard, ['/grid_mapper_node']) == []


def test_restated_reads_wildcard_sections():
    # A package's defaults keyed '/**/<node>' are its defaults; so is a product's override.
    info = {'nodes': [{'node': 'docking_node', 'configs': [(Goal, 'goal.')]}]}
    files = [{'/**/docking_node': {'ros__parameters': {'goal': {'distance': 1.0}}}}]
    defaults = testing.package_defaults(info, files)
    assert defaults['docking_node']['goal.distance'].default == 1.0
    overrides = {'/**/docking_node': {'ros__parameters': {'goal': {'distance': 1.0}}}}
    assert testing.restated(overrides, defaults) == ['docking_node:goal.distance']


def test_wildcard_sections_reach_a_node_in_any_namespace():
    # rcl matches a bare 'x' to '/x' only: the merged file keys a node '/**/x', in file order.
    data = {
        'grid_mapper_node': {'ros__parameters': {'a': 1}},
        '/**': {'ros__parameters': {'c': 3}},
        '/ns/x': {'ros__parameters': {'d': 4}},
        '/**/ns/y': {'ros__parameters': {'e': 5}},
    }
    out = params.wildcard_sections(data)
    assert list(out) == ['/**/grid_mapper_node', '/**', '/ns/x', '/**/ns/y']
    assert out['/**/grid_mapper_node'] == data['grid_mapper_node']
    assert params.node_sections(out) == params.node_sections(data)
