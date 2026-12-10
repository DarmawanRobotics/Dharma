"""The sensor heads of the visibility model: their mounts (TF) and measured masks (files)."""

from __future__ import annotations

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from dharma_perception.core.config_visibility import VisibilityConfig
from dharma_perception.core.seeing import Seeing
from dharma_perception.core.visibility import Mask
from dharma_utils.config import ConfigError


def mask_path(name: str) -> str:
    """Return the file name: absolute, ~ or $VAR expanded, or '<package>/<path>' in its share."""
    path = os.path.expandvars(os.path.expanduser(name))
    if os.path.isabs(path) or os.path.exists(path):
        return path
    package, _, rest = path.partition('/')
    try:
        return os.path.join(get_package_share_directory(package), rest)
    except (PackageNotFoundError, ValueError):
        return path


def load_masks(names: tuple[str, ...], heads: int) -> list[Mask | None]:
    """Return one mask per head (None: field of view only); raise ConfigError naming a bad file."""
    if not names:
        return [None] * heads
    out, problems = [], []
    for name in names:
        if not name:
            out.append(None)
            continue
        path = mask_path(name)
        try:
            out.append(Mask.load(path))
        except (OSError, KeyError, ValueError) as error:
            problems.append(f'visibility.masks: {name!r} ({path}): {error}')
    if problems:
        raise ConfigError(problems)
    return out


class HeadMounts:
    """Waits for the TF of every head, then builds the visibility table of seeing."""

    def __init__(self, node, seeing: Seeing, config: VisibilityConfig):
        self.node = node
        self.seeing = seeing
        self.heads = config.heads
        self.masks = load_masks(config.masks, len(config.heads))
        self.base = node.robot.frames.base
        for head in self.heads:
            node.tf.static(self.base, head)  # start listening now

    def update(self):
        """Build the table once every mount is known; until then warn (throttled)."""
        if self.seeing.ready:
            return
        mounts = [self.node.tf.static(self.base, head) for head in self.heads]
        missing = [head for head, mount in zip(self.heads, mounts) if mount is None]  # same length
        if missing:
            self.node.log.warning(
                'waiting for the sensor head TF: perception/safety_unseen all unseen',
                heads=missing, target=self.base, throttle=5.0,
            )  # fmt: skip
            return
        self.seeing.set_heads(mounts, self.masks)
        self.node.log.info('visibility table built', heads=list(self.heads))
        for warning in self.seeing.warnings:  # overlapping fields: liveness is weaker
            self.node.log.warning('visibility heads overlap', detail=warning)
