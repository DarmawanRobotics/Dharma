"""odometry.launch.py on Foxy: per-node copies of every parameter file, the gate's included."""

from __future__ import annotations

from pathlib import Path
import shlex

import pytest
import rclpy
from test_launch import context, params_files
import yaml

from dharma_utils.ros import compat
import dharma_utils.ros.launch as dl


def sections(path: str) -> set:
    """Return the top-level keys of a parameters file."""
    return set(yaml.safe_load(Path(path).read_text()))


@pytest.mark.parametrize('ns', ['', 'robot1'])
def test_on_foxy_every_node_gets_a_copy_without_wildcard_sections(launch_module, monkeypatch, ns):
    """Foxy matches only '/**' and the full name, so a '/**/<node>' section would reach no node."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', False)
    gated = []
    gate = launch_module.gate_prefix
    monkeypatch.setattr(launch_module, 'gate_prefix', lambda a, f: gated.append(f) or gate(a, f))
    ctx = context(method='fast_lio', save_map='true', leg_odom_topic='/legs')
    ctx.launch_configurations['ros_namespace'] = ns
    fast_lio, monitor = launch_module.launch_setup(ctx)
    for action, node in ((fast_lio, launch_module.FAST_LIO), (monitor, launch_module.MONITOR)):
        *copies, overrides = params_files(action, ctx)
        assert sections(copies[0]) == {'/**'}  # a copy for this node alone (dharma_utils)
        assert not any(key.startswith('/**/') for f in copies for key in sections(f))
        assert sections(overrides) == {dl.full_name(node, ns)}
    # the gate runs at the root: it takes only its own --ros-args, not the node's namespace
    assert not any(key.startswith('/**/') for f in gated[0] for key in sections(f))


def gate_values(prefix: str, names: tuple) -> dict:
    """Return the parameters rcl gives odometry_gate from the --params-file of its prefix."""
    words = shlex.split(prefix)
    files = [words[i + 1] for i, word in enumerate(words[:-1]) if word == '--params-file']
    ros_args = ['--ros-args'] + [x for f in files for x in ('--params-file', f)]
    compat.init()
    try:
        probe = rclpy.create_node(
            'odometry_gate',
            cli_args=ros_args,
            automatically_declare_parameters_from_overrides=True,
        )
        found = {n: probe.get_parameter(n).value for n in names if probe.has_parameter(n)}
        probe.destroy_node()
        return found
    finally:
        compat.try_shutdown()


@pytest.mark.parametrize('wildcard', [True, False], ids=['galactic+', 'foxy'])
@pytest.mark.parametrize('ns', ['', 'robot1'])
def test_the_gate_reads_its_section_of_every_file(
    launch_module, monkeypatch, tmp_path, wildcard, ns
):
    """A '/**/odometry_gate' value of the robot, params or site file reaches the gate on Foxy."""
    monkeypatch.setattr(dl, 'WILDCARD_SECTIONS', wildcard and dl.WILDCARD_SECTIONS)
    files = {}
    for name, tilt in (('robot_params', 4.0), ('params_file', 5.0), ('site_config', 6.0)):
        files[name] = tmp_path / f'{name}.yaml'
        section = {'/**/odometry_gate': {'ros__parameters': {'max_tilt_deg': tilt}}}
        if name == 'robot_params':
            section['/**/odometry_gate']['ros__parameters']['imu_topic'] = '/robot/imu'
        files[name].write_text(yaml.safe_dump(section))
    prefixes = []
    gate = launch_module.gate_prefix
    monkeypatch.setattr(launch_module, 'gate_prefix', lambda a, f: prefixes.append(gate(a, f)))
    ctx = context(method='fast_lio', **{name: str(f) for name, f in files.items()})
    ctx.launch_configurations['ros_namespace'] = ns
    launch_module.launch_setup(ctx)
    found = gate_values(prefixes[0], ('imu_topic', 'max_tilt_deg'))
    assert found == {'imu_topic': '/robot/imu', 'max_tilt_deg': 6.0}  # the site file is last
