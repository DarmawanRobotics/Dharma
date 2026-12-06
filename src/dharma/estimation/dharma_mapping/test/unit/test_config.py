"""Configuration defaults: the sites directory is the one of dharma_utils."""

from __future__ import annotations

from dharma_mapping.core import config
from dharma_utils import io


def test_every_sites_dir_default_is_the_dharma_utils_constant():
    assert config.SiteConfig().sites_dir is io.SITES_DIR
    assert config.MapperConfig().sites_dir is io.SITES_DIR
    assert config.RecorderConfig().sites_dir is io.SITES_DIR


def test_mapping_defines_no_sites_dir_of_its_own():
    assert config.SITES_DIR is io.SITES_DIR
