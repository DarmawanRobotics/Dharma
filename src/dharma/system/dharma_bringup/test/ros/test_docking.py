"""Docking: off unless the product's config/bringup.yaml turns it on."""

from __future__ import annotations

from test_launch import (
    hermetic,
    include_arguments,
    merged_parameters,
    packages,
    product_file,
    robot,
    sim,
)

from dharma_bringup import stack

__all__ = ['hermetic', 'packages', 'product_file']  # fixtures shared with test_launch.py


def docking(actions) -> tuple:
    """Return navigation's docking argument and whether health expects the docking node."""
    nodes = merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']['nodes']
    expected = f'/{stack.DOCKING_NODE}' in nodes['expected']
    return include_arguments(actions)['dharma_navigation']['docking'], expected


def test_docking_is_off_without_a_product_file(product_file):
    assert docking(robot()) == ('false', False)
    assert docking(sim()) == ('false', False)


def test_the_sim_block_turns_docking_on_for_the_simulator_only(product_file):
    product_file({'sim': {'docking': True}})
    assert docking(sim()) == ('true', True)
    assert docking(robot()) == ('false', False)


def test_the_top_level_key_turns_docking_on_for_both_launches(product_file):
    product_file({'docking': True})
    assert docking(robot()) == ('true', True)
    assert docking(sim()) == ('true', True)


def test_the_command_line_turns_docking_off(product_file):
    product_file({'docking': True})
    assert docking(robot(docking='false')) == ('false', False)
