"""Tag corrections are logged at INFO on change only; the poll runs only with a tag to find."""

from __future__ import annotations

import threading
from types import SimpleNamespace

import pytest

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


class FakeTimer:
    """A node timer that counts its resets."""

    def __init__(self, period: float, callback):
        self.period, self.callback = period, callback
        self.canceled, self.resets = False, 0

    def cancel(self):
        self.canceled = True

    def reset(self):
        self.canceled, self.resets = False, self.resets + 1

    def is_canceled(self) -> bool:
        return self.canceled


def test_the_tag_poll_runs_only_while_a_tag_is_looked_for():
    localizer = SimpleNamespace(tags={}, session=None)
    node = SimpleNamespace(lock=threading.RLock(), localizer=localizer)
    node.every = lambda period, callback, group=None: FakeTimer(period, callback)
    tags = TagInput(node, poll_hz=10.0)
    timer = tags.timer
    assert timer.period == pytest.approx(0.1) and timer.callback == tags.poll
    assert timer.canceled  # declared tags only, none surveyed: no TF read for tags
    tags.watch()
    assert timer.canceled
    localizer.tags = {'tag_a': None}  # a surveyed tag
    tags.watch()
    tags.watch()
    assert not timer.canceled and timer.resets == 1  # a running poll keeps its period
    localizer.tags = {}
    tags.watch()  # from a service's callback group: never a cancel there (Foxy, see watch)
    assert not timer.canceled
    tags.poll()  # the poll stops its own timer, before any TF read
    assert timer.canceled
    localizer.session = SimpleNamespace(frames=('tag_b',))  # a recording of declared tags
    tags.watch()
    assert not timer.canceled and timer.resets == 2
    localizer.session = None
    tags.watch()
    assert not timer.canceled
    tags.poll()
    assert timer.canceled
    tags.poll()  # a late call of a stopped poll changes nothing
    assert timer.canceled and timer.resets == 2


def test_watch_from_another_thread_never_cancels_the_poll():
    """Only the poll's own callback cancels its timer: no cancel can meet the executor's take."""
    localizer = SimpleNamespace(tags={'tag_a': None}, session=None)
    node = SimpleNamespace(lock=threading.RLock(), localizer=localizer)
    node.every = lambda period, callback, group=None: FakeTimer(period, callback)
    tags = TagInput(node, poll_hz=10.0)
    tags.watch()
    cancels = []
    tags.timer.cancel = lambda: cancels.append(threading.current_thread().name)
    localizer.tags = {}

    def services():
        for _ in range(100):
            tags.watch()

    thread = threading.Thread(target=services, name='services')
    thread.start()
    thread.join()
    assert cancels == []
    tags.poll()
    assert cancels == [threading.current_thread().name]  # the poll's own thread
