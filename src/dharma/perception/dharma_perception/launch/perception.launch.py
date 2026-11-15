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


def _parameter_files(context) -> list:
    """Return [package defaults, robot_params?, params_file?] (set files must exist)."""
    share = get_package_share_directory(PACKAGE)
    default = os.path.join(share, 'config', 'perception_params.yaml')
    files = [default]
    for name in ('robot_params', 'params_file'):
        path = LaunchConfiguration(name).perform(context).strip()
        if path and path != default:
            if not os.path.isfile(path):
                raise FileNotFoundError(f'{name}: {path} does not exist')
            files.append(path)
    return files


def _overrides(context) -> dict:
    """Return the non-empty launch argument overrides (an empty argument overrides nothing)."""
    sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    return {'use_sim_time': sim_time == 'true'} if sim_time else {}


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
    files = _parameter_files(context)
    overrides = _overrides(context)

    def params(node: str) -> list:
        # the overrides also go under the node's name: on Foxy they beat its section of the
        # defaults file only there
        return files + dl.node_overrides(node, overrides)

    log = ['--log-level', LaunchConfiguration('log_level').perform(context)]
    image = LaunchConfiguration('camera_image').perform(context)
    info = LaunchConfiguration('camera_info').perform(context)
    detector = LaunchConfiguration('fiducials_detector').perform(context).strip().lower()
    if detector not in DETECTORS:
        raise ValueError(f'fiducials_detector: {detector!r}, use one of {DETECTORS}')
    on = LaunchConfiguration('fiducials').perform(context).strip().lower() == 'true'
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
            condition=IfCondition(LaunchConfiguration('fiducials')),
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
            condition=IfCondition(LaunchConfiguration('draw_tags')),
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
                'fiducials', default_value='true', description='camera throttle + apriltag_ros'
            ),
            DeclareLaunchArgument(
                'fiducials_detector',
                default_value='apriltag',
                description='apriltag (apriltag_ros) | aruco (aruco_detector_node)',
            ),
            DeclareLaunchArgument('camera_image', default_value='/camera/camera/color/image_raw'),
            DeclareLaunchArgument('camera_info', default_value='/camera/camera/color/camera_info'),
            DeclareLaunchArgument(
                'draw_tags', default_value='false', description='apriltag_draw (debug)'
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
