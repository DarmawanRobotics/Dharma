from __future__ import annotations

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('dharma_sim')

from e2e import drive_route

from dharma_interfaces.msg import LocalizationStatus


def status(state: int, source: str) -> LocalizationStatus:
    return LocalizationStatus(state=state, source=source)


def test_the_run_waits_for_a_tag():
    assert drive_route.from_a_tag(status(LocalizationStatus.LOCALIZED, 'tag:patrol_start'))
    assert drive_route.from_a_tag(status(LocalizationStatus.UNCERTAIN, 'tag:charging_dock'))


@pytest.mark.parametrize('source', ['pose_estimate', 'origin', 'scan_match', ''])
def test_a_pose_not_from_a_tag_does_not_count(source):
    assert not drive_route.from_a_tag(status(LocalizationStatus.LOCALIZED, source))


def test_no_localization_does_not_count():
    assert not drive_route.from_a_tag(status(LocalizationStatus.NONE, 'tag:patrol_start'))
