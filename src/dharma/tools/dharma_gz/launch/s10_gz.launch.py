"""The S10 in Gazebo with the stack of the robot: world, bridge, driver shim, people, Dharma."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dharma_gz.core.site import SPAWN, write_overlay, write_site
from dharma_gz.core.world_map import write_map

SIM = {'use_sim_time': True}


def _arg(context, name: str) -> str:
    return LaunchConfiguration(name).perform(context)


def _launch(context):
    share = get_package_share_directory('dharma_gz')
    config = os.path.expanduser(_arg(context, 'config'))
    if not os.path.isfile(os.path.join(config, 'robot.yaml')):
        raise RuntimeError(f'config:={config} has no robot.yaml (the S10 folder of dharma_robots)')
    work = os.path.expanduser(_arg(context, 'work'))  # one per simulator run at a time
    sites_dir = _arg(context, 'sites_dir') or os.path.join(work, 'sites')
    write_site(sites_dir, _arg(context, 'site'))
    world = os.path.join(share, 'worlds', f'{_arg(context, "world")}.sdf')
    write_map(world, sites_dir, _arg(context, 'site'), SPAWN)  # the planner detours on it
    extra = {}
    if _arg(context, 'extra'):  # {node: {parameter: value}} on top of the overlay
        import yaml

        with open(os.path.expanduser(_arg(context, 'extra'))) as f:
            extra = yaml.safe_load(f) or {}
    overlay = write_overlay(os.path.join(work, 's10_gz.yaml'), config, extra)
    # without a window: the server renders the LiDARs offscreen (EGL); with it, on the display
    gui = _arg(context, 'gui') == 'true'
    gz = ['gz', 'sim', '-r', world] + ([] if gui else ['-s', '--headless-rendering'])
    description = os.path.join(get_package_share_directory('s10_description'), 'urdf',
                               's10.urdf.xacro')  # fmt: skip
    actions = [
        ExecuteProcess(cmd=gz, output='screen'),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_bridge',
            parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace='s10',
            parameters=[SIM, {'robot_description': _xacro(description)}],
        ),
        Node(package='dharma_gz', executable='cloud_merge_node', parameters=[SIM], respawn=True,
             respawn_delay=1.0),
        Node(package='dharma_gz', executable='s10_shim_node', parameters=[SIM], respawn=True,
             respawn_delay=1.0),
        Node(
            package='dharma_gz',
            executable='scenario_node',
            parameters=[
                SIM,
                {
                    'scenario': _arg(context, 'scenario'),
                    'world': _arg(context, 'world'),
                    'report': os.path.join(work, 'judge.json'),
                },
            ],
        ),
    ]
    if _arg(context, 'dharma') == 'true':
        bringup = os.path.join(get_package_share_directory('dharma_bringup'), 'launch',
                               'robot.launch.py')  # fmt: skip
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={'config': config, 'use_sim_time': 'true', 'params_file': overlay,
                              'sites_dir': sites_dir, 'site': _arg(context, 'site'),
                              'fiducials': 'false'}.items(),
        ))  # fmt: skip
    return actions


NVIDIA_EGL = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'


def _gpu() -> list:
    """Render the LiDARs on an NVIDIA GPU when there is one (Mesa's EGL fails on it: 2 Hz)."""
    if not os.path.isfile(NVIDIA_EGL) or '__EGL_VENDOR_LIBRARY_FILENAMES' in os.environ:
        return []
    return [SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', NVIDIA_EGL)]


def _xacro(path: str) -> str:
    import xacro

    return xacro.process_file(path).toxml()


def generate_launch_description():
    share = get_package_share_directory('dharma_gz')
    models = os.path.join(share, 'models')
    resource = os.pathsep.join(
        p for p in (os.environ.get('GZ_SIM_RESOURCE_PATH', ''), models) if p
    )
    args = [
        ('config', os.environ.get('DHARMA_ROBOT_CONFIG', ''), 'the S10 folder of dharma_robots'),
        ('world', 'mall', 'world of dharma_gz/worlds'),
        ('scenario', 'empty', 'people: empty, crossing, oncoming, standing, nose, mixed'),
        ('gui', 'false', 'true: the Gazebo window'),
        ('dharma', 'true', 'false: the simulator alone'),
        ('work', '~/.dharma/gz', 'the run\'s files: overlay, judge.json, sites (one per run)'),
        ('sites_dir', '', 'where the trial site is written (empty: <work>/sites)'),
        ('site', 'mall', 'the trial site (routes aisle, loop)'),
        ('extra', '', 'YAML {node: {parameter: value}} on top of the stack (e.g. the controller)'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
        + [
            SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource),
            SetEnvironmentVariable('DHARMA_TUNING_FILE', ''),  # never the PC's tuning.yaml
        ]
        + _gpu()
        + [
            OpaqueFunction(function=_launch),
        ]
    )
