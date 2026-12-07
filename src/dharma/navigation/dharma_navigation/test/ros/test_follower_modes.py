"""path_follower_node: avoidance modes get their <mode>.* parameters, the names are choices."""

from __future__ import annotations

from dataclasses import dataclass

import pytest
from rclpy.parameter import Parameter
from ros_rig import measured_robot

from dharma_navigation.core.avoidance_modes import AVOIDANCE_MODES, AvoidanceMode
from dharma_navigation.core.controllers import CONTROLLERS
from dharma_navigation.core.path.route import Route
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_utils.config import param
from dharma_utils.io import RoutePoint


@dataclass(frozen=True)
class GapConfig:
    """Parameters of GapMode."""

    clearance: float = param(0.4, min=0.0, max=2.0, unit='m', doc='gap kept to obstacles')


class GapMode(AvoidanceMode):
    """A third-party mode with parameters, like a local planner."""

    Config = GapConfig


@pytest.fixture
def plugged(tmp_path, monkeypatch):
    """Install a distribution with the gap mode in dharma.avoidance_modes for this test."""
    dist = tmp_path / 'dharma_gap_plugin-1.0.dist-info'
    dist.mkdir()
    (dist / 'METADATA').write_text('Metadata-Version: 2.1\nName: dharma-gap-plugin\nVersion: 1\n')
    (dist / 'entry_points.txt').write_text(f'[dharma.avoidance_modes]\ngap = {__name__}:GapMode\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    monkeypatch.setattr(AVOIDANCE_MODES, '_classes', dict(AVOIDANCE_MODES._classes))
    monkeypatch.setattr(AVOIDANCE_MODES, '_loaded', False)


def description(node, name: str) -> str:
    return node.describe_parameters([name])[0].description


def test_a_mode_gets_its_parameters_live(ros, plugged):
    params = [*measured_robot(), Parameter('gap.clearance', value=0.6)]
    node = PathFollowerNode(parameter_overrides=params)
    try:
        assert node.get_parameter('gap.clearance').value == 0.6
        assert node.set_parameters([Parameter('avoidance_mode', value='gap')])[0].successful
        node.follower.set_route(Route.from_points([RoutePoint(0.0, 0.0), RoutePoint(4.0, 0.0)]))
        assert node.follower.tracker.mode.config == GapConfig(clearance=0.6)
        assert node.set_parameters([Parameter('gap.clearance', value=0.3)])[0].successful
        assert node.follower.tracker.mode.config == GapConfig(clearance=0.3)
        assert not node.set_parameters([Parameter('gap.clearance', value=5.0)])[0].successful
        assert description(node, 'avoidance_mode').endswith(
            '("" | gap | off | path_shift | reactive)'
        )
    finally:
        node.destroy_node()


def test_the_builtin_modes_declare_nothing_and_the_names_are_choices(ros):
    node = PathFollowerNode(parameter_overrides=measured_robot())
    try:
        assert not node.get_parameters_by_prefix('off')  # foxy: no list_parameters
        assert not node.get_parameters_by_prefix('reactive')
        assert description(node, 'avoidance_mode').endswith('("" | off | path_shift | reactive)')
        controllers = ' | '.join(CONTROLLERS.names())
        assert description(node, 'controller').endswith(f'("" | {controllers})')
    finally:
        node.destroy_node()
