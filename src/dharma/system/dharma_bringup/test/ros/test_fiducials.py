"""Fiducials are off unless the product turns them on (CLEANUP A3)."""

from __future__ import annotations

from stub_product import PRODUCT
from test_launch import declared, merged_parameters, robot

from dharma_bringup import launch as product_launch
from dharma_bringup import stack

TAG_NODES = {'/apriltag_throttle', '/aruco_detector_node', '/apriltag'}


def expected_nodes(actions) -> set:
    """Return the nodes health expects in the merged parameters of the actions."""
    params = merged_parameters(actions)[stack.HEALTH_NODE]['ros__parameters']
    return set(params['nodes']['expected'])


def test_the_options_start_no_fiducials():
    assert stack.Options().fiducials is False
    assert not TAG_NODES & set(stack.node_names(stack.Options()))


def test_robot_starts_no_fiducials_and_health_expects_no_detector(packages):
    assert declared(product_launch.robot(PRODUCT))['fiducials'] == 'false'
    assert not TAG_NODES & expected_nodes(robot())


def test_the_product_file_turns_fiducials_on(product_file):
    product_file({'fiducials': True})
    assert declared(product_launch.robot(PRODUCT))['fiducials'] == 'true'
    assert {'/apriltag_throttle', '/aruco_detector_node'} <= expected_nodes(robot())
