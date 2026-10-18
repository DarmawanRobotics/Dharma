#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the control mux (cmd_vel/nav + cmd_vel/remote -> cmd_vel)."""
    default_params = os.path.join(
        get_package_share_directory('dharma_control'), 'config', 'control_params.yaml'
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('params_file', default_value=default_params),
            Node(
                package='dharma_control',
                executable='control_mux_node',
                name='control_mux_node',
                output='screen',
                parameters=[LaunchConfiguration('params_file')],
            ),
        ]
    )
