"""RViz markers of the known tags."""

from __future__ import annotations

import pytest

pytest.importorskip('visualization_msgs')

from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from dharma_localization.utils.markers import tag_markers
from dharma_utils.io import SiteTag

POSE = (1.0, 2.0, 0.5, 0.0, 0.0, 0.0, 1.0)


def test_each_plate_has_the_size_of_its_tag():
    tags = {
        'a': SiteTag('a', 1, 'tag36h11', 0.2, pose=POSE),
        'b': SiteTag('b', 2, 'tag36h11', 0.1, pose=POSE),
        'unsurveyed': SiteTag('unsurveyed', 3, 'tag36h11', 0.3),
    }
    plates = [m for m in tag_markers(tags, 'map', Header().stamp).markers if m.type == Marker.CUBE]
    assert sorted(p.scale.x for p in plates) == pytest.approx([0.1, 0.2])
