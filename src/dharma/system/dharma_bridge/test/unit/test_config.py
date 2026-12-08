"""Configuration dataclasses: defaults, ranges and cross-field checks."""

from __future__ import annotations

import pytest

from dharma_bridge.core import config as config_module
from dharma_bridge.core.config import (
    BridgeConfig,
    CommandConfig,
    DriveConfig,
    LidarConfig,
    LinkConfig,
    VideoConfig,
)
from dharma_bridge.core.load import THERMAL_ZONES
from dharma_utils.config import ConfigError, build, entries
from dharma_utils.io import SITES_DIR


def test_defaults():
    config = build(BridgeConfig)
    assert config.link.port == 9870 and config.link.station_address == 1
    assert config.link.session_timeout_sec == 3.0 and config.link.discovery is True
    assert config.drive.source == 'handheld' and config.drive.joy_timeout_sec == 0.3
    assert config.drive.preempt_sources == () and config.drive.charge_state_topic == ''
    assert config.telemetry.state_hz == 10.0
    assert config.commands.mux_node == 'control_mux_node'
    # the default of the path loader's remember_file
    assert config.commands.loaded_route_file == '~/.dharma/last_route'
    assert config.commands.call_timeout_sec == 2.0
    assert config.commands.long_call_timeout_sec == 65.0
    assert config.commands.robot_commands == ()
    assert config.commands.robot_call_timeout_sec == 10.0
    assert config.video.host == '' and config.video.cameras == () and config.video.user == ''
    assert (config.video.webrtc_port, config.video.rtsp_port) == (8889, 8554)
    assert (config.video.jpeg_width, config.video.jpeg_quality) == (640, 8)
    assert config.video.jpeg_max_fps == 10.0
    assert config.lidar.topic == 'perception/cloud_preview'  # not the LiDAR: lidar_sector_node's
    assert config.lidar.hz == 5.0
    assert (config.lidar.max_points, config.lidar.range_m) == (1500, 30.0)


def test_robot_commands():
    names = ['stand_up', 'sit_down', 'emergency_stop', 'gait_2']
    assert build(BridgeConfig, {'commands.robot_commands': names}).commands.robot_commands == (
        'stand_up',
        'sit_down',
        'emergency_stop',
        'gait_2',
    )


@pytest.mark.parametrize(
    ('names', 'match'),
    [
        (['/robot/stand_up'], 'not one name'),
        (['ns/stand_up'], 'not one name'),
        (['2fast'], 'not one name'),
        (['stand up'], 'not one name'),
        (['stand_up', 'stand_up'], 'listed twice'),
    ],
)
def test_robot_commands_are_names_below_the_driver_namespace(names, match):
    with pytest.raises(ConfigError, match=match):
        build(BridgeConfig, {'commands.robot_commands': names})


def test_sites_dir_default_is_the_stack_constant():
    """The routes are read where dharma_utils puts the sites, not from a copy of its path."""
    assert config_module.SITES_DIR is SITES_DIR
    assert build(BridgeConfig).commands.sites_dir == SITES_DIR


def test_secrets_are_files_not_values():
    names = {e.name for e in entries(BridgeConfig)}
    assert 'link.key_file' in names and 'link.password_file' in names
    assert not any(n.endswith(('.key', '.password', '.token')) for n in names)


def test_safety_values_are_not_live():
    live = {e.name for e in entries(BridgeConfig) if e.spec.live}
    for name in ('link.port', 'link.key_file', 'drive.source', 'drive.status_timeout_sec'):
        assert name not in live


def test_only_the_load_period_is_live():
    """bridge_node._on_config takes this one change; another live value needs its own."""
    live = {e.name for e in entries(BridgeConfig) if e.spec.live}
    assert live == {'telemetry.load_period_sec'}


def test_fast_lane_parameters_are_read_at_the_start():
    config = build(BridgeConfig)
    assert config.link.ingress_thread is True and config.video.ffmpeg_cpus == ()
    values = {'link.ingress_thread': False, 'video.ffmpeg_cpus': [0, 1, 2, 3]}
    changed = build(BridgeConfig, values)
    assert changed.link.ingress_thread is False and changed.video.ffmpeg_cpus == (0, 1, 2, 3)
    live = {e.name for e in entries(BridgeConfig) if e.spec.live}
    assert not live & set(values)


@pytest.mark.parametrize('cpus', [[-1], [0, 1024], ['0'], [0.5]])
def test_ffmpeg_cpus_are_cpu_numbers(cpus):
    with pytest.raises(ConfigError, match=r'video\.ffmpeg_cpus'):
        build(BridgeConfig, {'video.ffmpeg_cpus': cpus})


@pytest.mark.parametrize('value', [1.0, 0.0, 0.5, 60.0])
def test_load_period(value):
    assert build(BridgeConfig).telemetry.load_period_sec == 1.0
    period = build(BridgeConfig, {'telemetry.load_period_sec': value}).telemetry.load_period_sec
    assert period == value


@pytest.mark.parametrize('value', [0.1, 0.49, 61.0, -1.0])
def test_load_period_is_off_or_at_least_half_a_second(value):
    with pytest.raises(ConfigError, match='load_period_sec'):
        build(BridgeConfig, {'telemetry.load_period_sec': value})


def test_load_thermal_zones():
    """The reader's own default; [''], the empty list of a ROS parameter, reads no zone."""
    assert build(BridgeConfig).telemetry.load_thermal_zones == THERMAL_ZONES
    zones = {'telemetry.load_thermal_zones': ['soc*', '']}
    assert build(BridgeConfig, zones).telemetry.load_thermal_zones == ('soc*',)
    none = {'telemetry.load_thermal_zones': ['']}
    assert build(BridgeConfig, none).telemetry.load_thermal_zones == ()


@pytest.mark.parametrize(
    ('name', 'value'),
    [('link.station_address', 0), ('link.station_address', 65535), ('link.port', 0)],
)
def test_ranges(name, value):
    with pytest.raises(ConfigError):
        build(BridgeConfig, {name: value})


def test_source_may_not_preempt_itself():
    with pytest.raises(ConfigError, match='preempt_sources'):
        build(BridgeConfig, {'drive.preempt_sources': ['handheld']})


def test_sections_exist():
    assert LinkConfig and DriveConfig and CommandConfig and VideoConfig and LidarConfig


S10_VIDEO = {
    'video.host': '10.21.33.103',
    'video.cameras': ['front', 'rear', 'left', 'right'],
    'video.paths': ['video4', 'video0', 'video2', 'video6'],
}


def test_s10_cameras():
    video = build(BridgeConfig, S10_VIDEO).video
    assert video.cameras == ('front', 'rear', 'left', 'right')
    assert video.paths == ('video4', 'video0', 'video2', 'video6')


@pytest.mark.parametrize(
    'host', ['10.21.33.103', 'mediamtx', 'cam-1.robot.local', '360cam', 'a', '0.0.0.0']
)
def test_hosts(host):
    assert build(BridgeConfig, {**S10_VIDEO, 'video.host': host}).video.host == host


@pytest.mark.parametrize(
    ('values', 'match'),
    [
        ({'video.host': 'http://10.21.33.103'}, 'host'),
        ({'video.host': '10.21.33.103:8889'}, 'host'),
        ({'video.host': '10.21.33.256'}, 'host'),
        ({'video.host': '10.21.33'}, 'host'),
        ({'video.host': '-cam'}, 'host'),
        ({'video.cameras': []}, 'none listed'),
        ({'video.paths': ['video4', 'video0', 'video2']}, '3 for 4 cameras'),
        ({'video.paths': ['video4', '../video0', 'video2', 'video6']}, 'MediaMTX path'),
        ({'video.paths': ['video4', 'a//b', 'video2', 'video6']}, 'MediaMTX path'),
        ({'video.paths': ['video4', 'a b', 'video2', 'video6']}, 'MediaMTX path'),
        ({'video.cameras': ['front', 'front', 'left', 'right']}, 'listed twice'),
        ({'video.cameras': ['front', 'rear cam', 'left', 'right']}, 'not a camera id'),
        ({'video.user': 'viewer'}, 'set both or neither'),
        ({'video.password_file': '~/.dharma/bridge/video'}, 'set both or neither'),
        ({'video.user': 'a:b', 'video.password_file': 'pw'}, 'colon'),
    ],
)
def test_video_problems(values, match):
    with pytest.raises(ConfigError, match=match):
        build(BridgeConfig, {**S10_VIDEO, **values})


def test_cameras_without_host_are_checked_but_allowed():
    video = build(BridgeConfig, {**S10_VIDEO, 'video.host': ''}).video
    assert video.host == '' and len(video.cameras) == 4
    with pytest.raises(ConfigError, match='one per camera'):
        build(BridgeConfig, {'video.cameras': ['front']})


@pytest.mark.parametrize(
    ('name', 'value'),
    [
        ('video.jpeg_max_fps', 0.0),
        ('video.jpeg_quality', 1),
        ('video.webrtc_port', 0),
        ('lidar.hz', 0.0),
        ('lidar.max_points', 0),
        ('lidar.range_m', 500.0),
    ],
)
def test_stream_ranges(name, value):
    with pytest.raises(ConfigError):
        build(BridgeConfig, {name: value})
