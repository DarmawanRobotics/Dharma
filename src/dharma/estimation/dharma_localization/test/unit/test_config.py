"""Configuration defaults: each fact defined once."""

from __future__ import annotations

from pathlib import Path
import re

from dharma_localization.core.config import LocalizationConfig
from dharma_utils.io import SITES_DIR

DEFAULTS_FILE = Path(__file__).resolve().parents[2] / 'config' / 'localization.yaml'
VENDOR_WORDS = ('livox', 'camera_init', 'cloud_registered')
SET_KEY = re.compile(r'^\s*(lio_odom_frame|lio_body_frame|imu_frame|imu_topic|cloud_topic):', re.M)


def test_sites_dir_default_is_the_shared_constant():
    assert LocalizationConfig().sites_dir is SITES_DIR


def test_no_estimator_frames_imu_or_cloud_topic_in_the_defaults():
    """A2: the estimator and its sensors come from the robot description, not from defaults."""
    cfg = LocalizationConfig()
    assert (cfg.lio_odom_frame, cfg.lio_body_frame, cfg.imu_frame) == ('', '', '')
    assert cfg.leveling.imu_topic == ''
    assert cfg.scan_match.cloud_topic == ''


def test_the_defaults_file_names_no_estimator_or_sensor():
    text = DEFAULTS_FILE.read_text()
    assert [word for word in VENDOR_WORDS if word in text] == []
    assert SET_KEY.findall(text) == []
