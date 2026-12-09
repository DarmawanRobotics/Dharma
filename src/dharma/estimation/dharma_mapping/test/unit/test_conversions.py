"""Message conversions: tags that do not fit a SiteTag message."""

from __future__ import annotations

import math

import pytest

from dharma_interfaces.msg import SiteTags
from dharma_mapping.core.site_store import declaration_problems
from dharma_mapping.utils.conversions import site_tags_msg
from dharma_utils.io import SiteTag


def test_ids_and_sizes_beyond_the_message_are_named_and_left_out():
    """An id above int32 would wrap onto a real tag; a size above float32 would be inf."""
    tags = [
        SiteTag('big', 2**32 + 4, 'tag36h11', 0.1),
        SiteTag('huge', 5, 'tag36h11', 1e40),
        SiteTag('ok', 4, 'tag36h11', 0.1),
    ]
    problems = declaration_problems(tags)
    assert any("'big'" in p and str(2**32 + 4) in p for p in problems)
    assert any("'huge'" in p and 'size' in p for p in problems)
    msg = site_tags_msg('lobby', tags, SiteTags().header.stamp)
    assert [(t.frame, t.id) for t in msg.tags] == [('ok', 4)]


def test_names_and_map_poses_reach_site_tags():
    """An old entry goes by its frame; a surveyed one carries x, y, z and the way it faces."""
    facing_west = (0.0, -math.sqrt(0.5), 0.0, math.sqrt(0.5))  # -90 deg about y: z along -x
    tags = [
        SiteTag('tag_1', 1, 'tag36h11', 0.15),
        SiteTag('tag36h11:5', 5, 'tag36h11', 0.16, 'dock', (1.0, 2.0, 0.4, *facing_west), 'Door'),
    ]
    msg = site_tags_msg('lobby', tags, SiteTags().header.stamp)
    old, door = msg.tags
    assert (old.name, old.surveyed, old.x, old.yaw) == ('tag_1', False, 0.0, 0.0)
    assert (door.name, door.frame, door.role, door.surveyed) == (
        'Door',
        'tag36h11:5',
        'dock',
        True,
    )
    assert (door.x, door.y, door.z) == pytest.approx((1.0, 2.0, 0.4))
    assert abs(door.yaw) == pytest.approx(math.pi)  # its z axis points along -x
    assert declaration_problems([*tags, SiteTag('t2', 2, 'tag36h11', 0.1, name='Door')]) == [
        "tags 'tag36h11:5' and 't2' share the name 'Door'"
    ]
