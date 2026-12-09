"""Configuration defaults: each fact defined once."""

from __future__ import annotations

from pathlib import Path
import re

import pytest

from dharma_localization.core.config import DockConfig, LocalizationConfig
from dharma_utils.config import ConfigError, build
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


def test_dock_localization_is_off_by_default_and_checked():
    dock = LocalizationConfig().dock
    assert not dock.enabled and dock.charge_state_topic == 'charge_state'
    assert (dock.settle_sec, dock.still_m, dock.still_deg) == (3.0, 0.02, 1.0)
    assert (dock.warn_m, dock.max_correction_m, dock.start_wait_sec) == (0.1, 3.0, 15.0)
    assert dock.auto_record and dock.validate() == []
    tighter = LocalizationConfig().estimator  # auto_record well inside LOCALIZED
    assert (dock.record_max_sigma_xy, dock.record_max_sigma_yaw_deg) == (0.1, 3.0)
    assert dock.record_max_sigma_xy < tighter.max_sigma_xy
    assert dock.record_max_sigma_yaw_deg < tighter.max_sigma_yaw_deg
    assert DockConfig(warn_m=3.0).validate() == ['warn_m must be below max_correction_m']
    assert DockConfig(warn_deg=50.0).validate() == ['warn_deg must be below max_correction_deg']
    assert DockConfig(warn_m=5.0, max_correction_m=0.0).validate() == []  # 0: no limit
    cfg = build(LocalizationConfig, {'dock.enabled': True, 'dock.settle_sec': 1.5})
    assert cfg.dock.enabled and cfg.dock.settle_sec == 1.5
    with pytest.raises(ConfigError, match=r'dock\.warn_deg must be below max_correction_deg'):
        build(LocalizationConfig, {'dock.warn_deg': 60.0})
    with pytest.raises(ConfigError, match=r'dock\.settle_sec'):
        build(LocalizationConfig, {'dock.settle_sec': 0.1})


def test_the_defaults_file_keeps_dock_localization_off():
    assert re.search(r'^    dock:\n      enabled: false', DEFAULTS_FILE.read_text(), re.M)
