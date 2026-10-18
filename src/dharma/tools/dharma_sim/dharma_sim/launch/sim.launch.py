#!/usr/bin/env python3
"""
The simulated robot: a kinematic quadruped with a ray-cast LiDAR in a 2D world.

It stands in for the robot driver, the LiDAR and the odometry. A product starts it next to its
own bringup with odometry:=external, e.g. `ros2 launch pashupati sim.launch.py`.

    ros2 launch dharma_sim sim.launch.py                    # the simulated robot alone
    ros2 launch dharma_sim sim.launch.py site:=mall_loop    # and draw the demo site from the world
    ros2 launch dharma_sim sim.launch.py rviz:=true         # with the dharma_rviz panels

Drop an obstacle on the route:
    ros2 topic pub --once /sim/obstacles geometry_msgs/msg/PoseArray \
        "{poses: [{position: {x: 2.0, y: -3.0}}]}"
"""

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from dharma_sim.site_fixture import write_site
from dharma_sim.world import World
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    """Start the simulated robot, draw the site if asked and optionally RViz."""
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns = arg('robot_ns')
    if arg('site'):
        sites_dir = os.path.expanduser(arg('sites_dir'))
        write_site(World.from_yaml(arg('world')), os.path.join(sites_dir, arg('site')))
    actions = [
        Node(
            package='dharma_sim',
            executable='sim_robot_node',
            name='sim_robot_node',
            output='screen',
            parameters=[
                {
                    'world_file': arg('world'),
                    'robot_ns': ns,
                    'autostart_nav': arg('autostart').lower() == 'true',
                }
            ],
        ),
    ]
    if arg('rviz').lower() == 'true':
        try:
            config = os.path.join(
                get_package_share_directory('dharma_rviz'), 'rviz', 'robot.rviz'
            )
        except PackageNotFoundError:
            config = ''
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', config] if config else [],
                remappings=[('battery', f'/{ns}/battery'), ('cmd_vel', f'/{ns}/cmd_vel')],
                output='log',
            )
        )
    return actions


def generate_launch_description():
    """Declare the simulation arguments."""
    share = get_package_share_directory('dharma_sim')
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'world', default_value=os.path.join(share, 'config', 'worlds', 'mall_loop.yaml')
            ),
            DeclareLaunchArgument('robot_ns', default_value='robot'),
            DeclareLaunchArgument(
                'autostart', default_value='false', description='start the route when localized'
            ),
            DeclareLaunchArgument(
                'site', default_value='', description='draw this site from the world if new'
            ),
            DeclareLaunchArgument('sites_dir', default_value='/tmp/dharma_sim/sites'),
            DeclareLaunchArgument('rviz', default_value='false'),
            OpaqueFunction(function=launch_setup),
        ]
    )
