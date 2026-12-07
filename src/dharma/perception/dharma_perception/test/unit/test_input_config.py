"""The LiDAR input has no sensor in its defaults: the robot names type, topic and frame."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from dharma_perception.core.config import InputConfig, PerceptionConfig
from dharma_utils.config import ConfigError, build

ROOT = Path(__file__).resolve().parents[2]
SENSOR_NAMES = ('livox', 'cloud_registered', 'camera_init', '/Odometry')


def test_input_defaults_name_no_sensor():
    """type, topics and frame are empty in the code defaults."""
    defaults = InputConfig()
    assert (defaults.type, defaults.livox_topic, defaults.pointcloud_topic, defaults.frame) == (
        '',
        '',
        '',
        '',
    )


def test_the_shipped_defaults_set_no_input_sensor():
    """perception_params.yaml leaves the input's type, topics and frame to the robot."""
    data = yaml.safe_load((ROOT / 'config' / 'perception_params.yaml').read_text())
    section = data['/**/lidar_sector_node']['ros__parameters']['input']
    assert set(section) == {'timeout_sec'}
    values = yaml.safe_dump(data['/**/lidar_sector_node'])
    assert not [n for n in SENSOR_NAMES if n in values]


def test_an_unset_input_type_is_a_named_error():
    """No input.type: the node refuses to start and says which value is missing."""
    with pytest.raises(ConfigError, match=r'input\.type is not set'):
        build(PerceptionConfig, {})


@pytest.mark.parametrize(
    ('kind', 'missing'),
    [
        ('livox_custom', 'livox_topic'),
        ('livox', 'livox_topic'),
        ('pointcloud2', 'pointcloud_topic'),
        ('laserscan', 'pointcloud_topic'),
    ],
)
def test_an_unset_input_topic_is_a_named_error(kind, missing):
    """The topic the adapter reads must be set; the other one may stay empty."""
    values = {'input.type': kind, 'front.k': 1, 'safety.k': 1}
    with pytest.raises(ConfigError, match=rf'input\.{missing} is not set'):
        build(PerceptionConfig, values)
    config = build(PerceptionConfig, {**values, f'input.{missing}': 'scan'})
    assert config.input.type == kind
