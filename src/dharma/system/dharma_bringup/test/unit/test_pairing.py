"""Perception visibility and the known-free rule are switched on together or not at all."""

from __future__ import annotations

import yaml

from dharma_bringup.pairing import visibility_problems

RULE = {'known_free': {'enabled': True}}


def stack(tmp_path, sections: dict) -> str:
    data = {f'/**/{node}': {'ros__parameters': p} for node, p in sections.items()}
    path = tmp_path / 'stack.yaml'
    path.write_text(yaml.safe_dump(data))
    return str(path)


def test_both_off_and_both_on_hold(tmp_path):
    assert visibility_problems([]) == []
    both = {
        'lidar_sector_node': {'visibility.enabled': True},
        'control_mux_node': RULE,
        'path_follower_node': {'known_free.enabled': True},
    }
    assert visibility_problems([stack(tmp_path, both)]) == []


def test_visibility_without_the_rule_is_a_problem(tmp_path):
    path = stack(
        tmp_path,
        {'lidar_sector_node': {'visibility': {'enabled': True}}, 'control_mux_node': RULE},
    )
    problems = visibility_problems([path])
    assert len(problems) == 1 and 'path_follower_node known_free.enabled' in problems[0]
    assert 'control_mux_node' not in problems[0]


def test_the_rule_without_visibility_is_a_problem(tmp_path):
    problems = visibility_problems([stack(tmp_path, {'control_mux_node': RULE})])
    assert len(problems) == 1 and 'stays inactive' in problems[0]
