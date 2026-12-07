"""Overrides that restate a package default, over fake dharma.console entries (no ROS)."""

from __future__ import annotations

from dataclasses import dataclass

from dharma_bringup import testing
from dharma_utils.config import param


@dataclass(frozen=True)
class GoalConfig:
    distance: float = param(0.75, unit='m')
    hooks: tuple[str, ...] = ()
    mode: str = 'auto'


def nodes() -> dict:
    """Return a package entry in the shape of a dharma.console nodes()."""
    return {
        'package': 'fake_navigation',
        'defaults': ['config/fake_params.yaml'],
        'nodes': [{'node': 'docking_node', 'section': 'Fake', 'configs': [(GoalConfig, 'goal.')]}],
    }


def section(**params) -> dict:
    return {'ros__parameters': params}


def test_restated_default_is_reported():
    defaults = testing.package_defaults(nodes(), [])
    overrides = {'docking_node': section(goal={'distance': 0.75, 'hooks': [''], 'mode': 'manual'})}
    assert testing.restated(overrides, defaults) == [
        'docking_node:goal.distance',
        'docking_node:goal.hooks',
    ]


def test_the_package_file_is_the_default():
    files = [{'docking_node': section(goal={'distance': 1.0}), '/**': section(goal={'mode': 'x'})}]
    defaults = testing.package_defaults(nodes(), files)
    overrides = {'/docking_node': section(goal={'distance': 1, 'mode': 'x'})}
    assert testing.restated(overrides, defaults) == [
        'docking_node:goal.distance',
        'docking_node:goal.mode',
    ]
    assert testing.restated({'docking_node': section(goal={'distance': 0.75})}, defaults) == []


def test_allowed_entries_are_not_reported():
    defaults = testing.package_defaults(nodes(), [])
    overrides = {'docking_node': section(goal={'distance': 0.75, 'hooks': []})}
    allowed = ['docking_node:goal.distance']
    assert testing.restated(overrides, defaults, allowed) == ['docking_node:goal.hooks']


def test_unknown_nodes_parameters_and_bad_values_are_left_to_other_checks():
    defaults = testing.package_defaults(nodes(), [])
    overrides = {
        '/**': section(robot={'name': 'r1'}),
        'other_node': section(distance=0.75),
        'docking_node': section(goal={'distance': 'near', 'unknown': 1}),
    }
    assert testing.restated(overrides, defaults) == []


def test_several_packages_merge_into_one_table():
    other = {**nodes(), 'nodes': [{'node': 'planner_node', 'configs': [(GoalConfig, '')]}]}
    defaults = {**testing.package_defaults(nodes(), []), **testing.package_defaults(other, [])}
    overrides = {'planner_node': section(mode='auto'), 'docking_node': section(goal={'mode': 'm'})}
    assert testing.restated(overrides, defaults) == ['planner_node:mode']
