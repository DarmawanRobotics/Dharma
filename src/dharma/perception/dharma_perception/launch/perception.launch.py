"""Launch lidar_sector_node and, optionally, the throttled tag detector (AprilTag or ArUco)."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

import dharma_utils.ros.launch as dl
from launch import LaunchDescription

PACKAGE = 'dharma_perception'
DETECTORS = ('apriltag', 'aruco')
TAG_IMAGE = 'perception/apriltag/image_rect'
TAG_INFO = 'perception/apriltag/camera_info'


def _arg(context, name: str) -> str:
    return LaunchConfiguration(name).perform(context)


def _parameters(context):
    """Return node -> [defaults, robot_params?, params_file?, arguments]; set files must exist."""
    defaults = os.path.join(
        get_package_share_directory(PACKAGE), 'config', 'perception_params.yaml'
    )
    files = [_arg(context, 'robot_params'), _arg(context, 'params_file')]
    sim_time = _arg(context, 'use_sim_time')
    namespace = dl.node_namespace(context)  # the one PushRosNamespace set, '' at the root

    def params(node: str) -> list:
        # '/**/<node>' sections reach the node in any namespace; Foxy matches only '/**' and
        # the full name, so there each file becomes a copy for this node; the launch arguments
        # also go under the node's full name, where they beat its sections of the files
        return dl.parameters(node, defaults, files, use_sim_time=sim_time, namespace=namespace)

    return params


def _node(name: str, executable: str, params, log: list, package: str = PACKAGE, **extra):
    """Return a respawning node with its parameter files and the log level."""
    return dl.node(
        package=package,
        executable=executable,
        name=name,
        output='screen',
        parameters=params(name),
        ros_arguments=log,
        respawn=True,
        respawn_delay=1.0,
        **extra,
    )


def _nodes(context):
    params = _parameters(context)
    log = ['--log-level', _arg(context, 'log_level')]
    image = _arg(context, 'camera_image')
    info = _arg(context, 'camera_info')
    detector = _arg(context, 'fiducials_detector').strip().lower()
    if detector not in DETECTORS:
        raise ValueError(f'fiducials_detector: {detector!r}, use one of {DETECTORS}')
    on = dl.boolean(_arg(context, 'fiducials'), 'fiducials')
    draw = dl.boolean(_arg(context, 'draw_tags'), 'draw_tags')
    tags = [('image_rect', TAG_IMAGE), ('camera_info', TAG_INFO)]
    return [
        _node('lidar_sector_node', 'lidar_sector_node', params, log),
        # the tag detector sees the camera at rate_hz only (localization needs a few poses/s)
        _node(
            'apriltag_throttle',
            'image_throttle_node',
            params,
            log,
            remappings=[
                ('in/image', image),
                ('in/camera_info', info),
                ('out/image', TAG_IMAGE),
                ('out/camera_info', TAG_INFO),
            ],
            condition=IfCondition(str(on).lower()),
        ),
        _node(
            'apriltag',
            'apriltag_node',
            params,
            log,
            package='apriltag_ros',
            remappings=[*tags, ('detections', 'perception/apriltag/detections')],
            condition=IfCondition(str(on and detector == 'apriltag').lower()),
        ),
        # ArUco markers on the same throttled camera, published on TF like apriltag_ros
        _node(
            'aruco_detector_node',
            'aruco_detector_node',
            params,
            log,
            remappings=[('image', TAG_IMAGE), ('camera_info', TAG_INFO)],
            condition=IfCondition(str(on and detector == 'aruco').lower()),
        ),
        dl.node(
            package='apriltag_draw',
            executable='apriltag_draw_node',
            name='apriltag_draw_node',
            output='screen',
            remappings=[
                ('tags', 'perception/apriltag/detections'),
                ('image', image),
                ('image_tags', 'perception/apriltag/image_tags'),
            ],
            condition=IfCondition(str(draw).lower()),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file', default_value='', description='parameters on top of the defaults'
            ),
            DeclareLaunchArgument(
                'robot_params', default_value='', description='robot profile (robot.* params)'
            ),
            DeclareLaunchArgument('use_sim_time', default_value=''),
            DeclareLaunchArgument('log_level', default_value='info'),
            DeclareLaunchArgument(
                'fiducials', default_value='false', description='camera throttle + tag detector'
            ),
            DeclareLaunchArgument(
                'fiducials_detector',
                default_value='aruco',
                description='aruco (aruco_detector_node, site/tags) | apriltag (apriltag_ros)',
            ),
            DeclareLaunchArgument('camera_image', default_value='/camera/camera/color/image_raw'),
            DeclareLaunchArgument('camera_info', default_value='/camera/camera/color/camera_info'),
            DeclareLaunchArgument(
                'draw_tags', default_value='false', description='apriltag_draw (debug)'
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
