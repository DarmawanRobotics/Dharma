"""Configuration defaults: each fact defined once."""

from __future__ import annotations

from dharma_localization.core.config import LocalizationConfig
from dharma_utils.io import SITES_DIR


def test_sites_dir_default_is_the_shared_constant():
    assert LocalizationConfig().sites_dir is SITES_DIR
