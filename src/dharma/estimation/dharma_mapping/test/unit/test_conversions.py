"""Message conversions: tags that do not fit a SiteTag message."""

from __future__ import annotations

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
