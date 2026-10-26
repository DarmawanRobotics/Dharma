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
    fiducials = IfCondition(LaunchConfiguration('fiducials'))
    on = LaunchConfiguration('fiducials').perform(context).strip().lower() == 'true'
    apriltag = IfCondition('true' if on and detector == 'apriltag' else 'false')
    aruco = IfCondition('true' if on and detector == 'aruco' else 'false')
    return [
        dl.node(
            package=PACKAGE,
            executable='lidar_sector_node',
            name='lidar_sector_node',
            output='screen',
            parameters=params('lidar_sector_node'),
            ros_arguments=log,
            respawn=True,
            respawn_delay=1.0,
        ),
        # the tag detector sees the camera at rate_hz only (localization needs a few poses/s)
        dl.node(
            package=PACKAGE,
            executable='image_throttle_node',
            name='apriltag_throttle',
            output='screen',
            parameters=params('apriltag_throttle'),
            ros_arguments=log,
            respawn=True,
            respawn_delay=1.0,
            remappings=[
                ('in/image', image),
                ('in/camera_info', info),
                ('out/image', 'perception/apriltag/image_rect'),
                ('out/camera_info', 'perception/apriltag/camera_info'),
            ],
            condition=fiducials,
        ),
        dl.node(
            package='apriltag_ros',
            executable='apriltag_node',
            name='apriltag',
            output='screen',
            parameters=params('apriltag'),
            ros_arguments=log,
            respawn=True,
            respawn_delay=1.0,
            remappings=[
                ('image_rect', 'perception/apriltag/image_rect'),
                ('camera_info', 'perception/apriltag/camera_info'),
                ('detections', 'perception/apriltag/detections'),
            ],
            condition=apriltag,
        ),
        # ArUco markers on the same throttled camera, published on TF like apriltag_ros
        dl.node(
            package=PACKAGE,
            executable='aruco_detector_node',
            name='aruco_detector_node',
            output='screen',
            parameters=params('aruco_detector_node'),
            ros_arguments=log,
            respawn=True,
            respawn_delay=1.0,
            remappings=[
                ('image', 'perception/apriltag/image_rect'),
                ('camera_info', 'perception/apriltag/camera_info'),
            ],
            condition=aruco,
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
