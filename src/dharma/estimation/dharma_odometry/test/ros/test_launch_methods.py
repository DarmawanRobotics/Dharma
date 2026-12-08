"""odometry.launch.py: a registered method's estimator, and no respawn of a refused start."""

from __future__ import annotations

import asyncio
import tempfile

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, TimerAction
from launch.events import Shutdown
import pytest
from test_launch import args, context
import yaml

from dharma_odometry import methods as registry
from dharma_odometry.core.still import REFUSED
import dharma_utils.ros.launch as dl


def node_arguments(launch_module, monkeypatch, **values) -> list[dict]:
    """Return the arguments of every dl.node call of launch_setup, each with its 'action'."""
    given, node = [], dl.node

    def record(**kwargs):
        action = node(**kwargs)
        given.append({**kwargs, 'action': action})
        return action

    monkeypatch.setattr(launch_module.dl, 'node', record)
    launch_module.launch_setup(context(**values))
    return given


def test_a_registered_method_starts_its_estimator(launch_module, monkeypatch, tmp_path):
    """A package adds a method with a descriptor: the launch starts it without a code change."""
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config' / 'my_lio.yaml').write_text('/**:\n  ros__parameters: {}\n')
    descriptor = {
        'estimator': {
            'package': 'my_lio',
            'executable': 'my_lio_node',
            'node': 'my_lio_node',
            'params_file': 'config/my_lio.yaml',
            'remappings': {'points': '/lidar/points'},
        },
        'publishes': {'topic': '/my_lio/odometry'},
    }
    (tmp_path / 'my_lio.yaml').write_text(yaml.safe_dump(descriptor))
    found = {
        **launch_module.methods(),
        **registry.load([('my_lio', str(tmp_path), 'my_lio.yaml')]),
    }
    monkeypatch.setattr(launch_module, 'methods', lambda: found)
    given = node_arguments(launch_module, monkeypatch, method='my_lio')
    estimator = given[0]['action']
    # Foxy's Node has neither node_package nor node_executable: read its private attributes there
    package = getattr(estimator, 'node_package', None) or estimator._Node__package
    executable = getattr(estimator, 'node_executable', None) or estimator._Node__node_executable
    assert (package, executable) == ('my_lio', 'my_lio_node')
    assert given[0]['remappings'] == [('points', '/lidar/points')]  # what the Node is given
    assert launch_module.parameter_files(args(method='my_lio'))[1:] == []  # no preset


@pytest.mark.filterwarnings('ignore:The loop argument is deprecated')  # Foxy's launch
def test_a_refused_start_is_not_respawned(launch_module, monkeypatch):
    """The gate refuses on every try (exit 78): the launch stops respawning; a crash respawns."""
    given = node_arguments(launch_module, monkeypatch, method='fast_lio')
    assert given[0]['on_exit'] is launch_module.stop_respawn_when_refused
    given = node_arguments(launch_module, monkeypatch, method='fast_lio', wait_still='false')
    assert 'on_exit' not in given[0]  # no gate, no refusal
    assert respawns(launch_module, exit_code=REFUSED) == 1
    assert respawns(launch_module, exit_code=2) > 1  # an estimator's own exit 2 respawns
    assert respawns(launch_module, exit_code=1) > 1


def respawns(launch_module, exit_code: int) -> int:
    """Return how often a respawning process that exits with exit_code started in 2.5 s."""
    with tempfile.NamedTemporaryFile('r') as starts:
        process = ExecuteProcess(
            cmd=['sh', '-c', f'echo x >> {starts.name}; exit {exit_code}'],
            respawn=True,
            respawn_delay=0.3,
            on_exit=launch_module.stop_respawn_when_refused,
        )
        stop = TimerAction(period=2.5, actions=[EmitEvent(event=Shutdown())])
        service = LaunchService()
        service.include_launch_description(LaunchDescription([process, stop]))
        loop = asyncio.new_event_loop()
        try:
            loop.run_until_complete(service.run_async())
        finally:
            loop.close()
        return len(starts.read().split())
