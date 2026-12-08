"""Configuration dataclasses: defaults, ranges and cross-field checks."""

from __future__ import annotations

import pytest

from dharma_bridge.core import config as config_module
from dharma_bridge.core.config import BridgeConfig, CommandConfig, DriveConfig, LinkConfig
from dharma_utils.config import ConfigError, build, entries
from dharma_utils.io import SITES_DIR


def test_defaults():
    config = build(BridgeConfig)
    assert config.link.port == 9870 and config.link.station_address == 1
    assert config.link.session_timeout_sec == 3.0 and config.link.discovery is True
    assert config.drive.source == 'handheld' and config.drive.joy_timeout_sec == 0.3
    assert config.drive.preempt_sources == ()
    assert config.telemetry.state_hz == 10.0
    assert config.commands.call_timeout_sec == 2.0
    assert config.commands.long_call_timeout_sec == 65.0
    assert config.commands.robot_commands == ()
    assert config.commands.robot_call_timeout_sec == 10.0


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
    assert LinkConfig and DriveConfig and CommandConfig
