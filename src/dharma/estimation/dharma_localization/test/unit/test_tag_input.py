"""Tag corrections are logged at INFO on change only, not at every poll."""

from __future__ import annotations

from dharma_localization.utils.tag_input import REPEAT_LOG_SEC, TagInput


def test_a_robot_standing_at_a_tag_logs_its_corrections_once():
    tags = TagInput(node=None)
    assert tags.announce('tag_a', auto_start=True, now=0.0)
    assert not any(tags.announce('tag_a', False, 0.5 * i) for i in range(1, 50))


def test_another_tag_a_start_or_a_quiet_while_is_news():
    tags = TagInput(node=None)
    assert tags.announce('tag_a', False, 0.0)
    assert tags.announce('tag_b', False, 0.5)
    assert not tags.announce('tag_b', False, 1.0)
    assert tags.announce('tag_b', True, 1.5)  # localized again after a reset
    assert not tags.announce('tag_b', False, 1.5 + REPEAT_LOG_SEC - 0.1)
    assert tags.announce('tag_b', False, 1.5 + REPEAT_LOG_SEC)
