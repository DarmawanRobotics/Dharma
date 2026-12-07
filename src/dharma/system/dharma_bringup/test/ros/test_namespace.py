"""stack_ns: every package launch and the simulator run under one namespace, the driver not."""

from __future__ import annotations

from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription
from stub_product import STUB
from test_launch import merged_parameters, notes, robot, sim

from dharma_bringup import stack


def pushed(actions) -> dict:
    """Return package -> the namespace its include runs in ('' when none is pushed)."""
    out = {}
    for group in (a for a in actions if isinstance(a, GroupAction)):
        ctx = LaunchContext()
        for sub in group.get_sub_entities():
            if isinstance(sub, IncludeLaunchDescription):
                source = sub.launch_description_source
                source.get_launch_description(LaunchContext())
                out[Path(source.location).parent.parent.name] = ctx.launch_configurations.get(
                    'ros_namespace', ''
                )
                break
            if 'Namespace' in type(sub).__name__ or 'LaunchConfiguration' in type(sub).__name__:
                sub.execute(ctx)
    return out


def test_every_include_of_the_simulator_runs_under_stack_ns(packages):
    namespaces = pushed(sim(stack_ns='fleet/r1'))
    assert set(namespaces) == {'dharma_sim', *(c[0] for c in stack.COMPONENTS.values())}
    assert set(namespaces.values()) == {'/fleet/r1'}, namespaces


def test_no_namespace_is_pushed_by_default(packages):
    assert set(pushed(robot()).values()) == {''}


def test_the_driver_keeps_its_own_namespace(packages):
    driver = packages / 'share' / 'my_driver' / 'launch' / 'bringup.launch.py'
    driver.parent.mkdir(parents=True, exist_ok=True)
    driver.write_text(STUB)
    namespaces = pushed(robot(robot_driver='my_driver', stack_ns='r1'))
    assert namespaces.pop('my_driver') == ''  # namespace:=<robot_ns> is its own argument
    assert set(namespaces.values()) == {'/r1'}


def test_health_expects_the_nodes_under_stack_ns(packages):
    data = merged_parameters(sim(stack_ns='fleet/r1'))
    expected = data[stack.HEALTH_NODE]['ros__parameters']['nodes']['expected']
    assert '/fleet/r1/health_monitor_node' in expected
    assert '/fleet/r1/sim_robot_node' in expected
    assert not [n for n in expected if n and not n.startswith('/fleet/r1/')], expected


def test_the_start_line_names_the_stack_namespace(packages):
    assert 'stack /fleet/r1,' in notes(sim(stack_ns='fleet/r1'))[0]
    assert 'stack /,' in notes(robot())[0]
