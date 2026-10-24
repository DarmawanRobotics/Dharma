from __future__ import annotations

from dharma_localization.core.sources.base import Measurement, Source
from dharma_localization.core.sources.pose_estimate import PoseEstimateSource
from dharma_localization.core.sources.scan_match import ScanMatchSource
from dharma_localization.core.sources.tag import TagSource
from dharma_utils.plugins import Registry

sources: Registry[Source] = Registry('dharma_localization.sources', Source)
sources.register('tag')(TagSource)
sources.register('pose_estimate')(PoseEstimateSource)
sources.register('scan_match')(ScanMatchSource)

__all__ = [
    'Measurement',
    'PoseEstimateSource',
    'ScanMatchSource',
    'Source',
    'TagSource',
    'sources',
]
