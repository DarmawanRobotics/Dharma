"""Replay window: each counter once, none more than 1,024 behind the highest."""

from __future__ import annotations

from dharma_bridge.core.replay import WINDOW, ReplayWindow


def test_reference_sequence():
    window = ReplayWindow()
    for counter in (0, 1, 5, 3):
        assert window.fresh(counter)
        window.mark(counter)
    assert not any(window.fresh(c) for c in (0, 1, 3, 5))
    assert window.fresh(2) and window.fresh(4) and window.fresh(6)
    window.mark(5 + WINDOW)
    assert not window.fresh(5) and not window.fresh(4)  # older than the window, taken or not
    assert window.fresh(6) and window.fresh(5 + WINDOW - 1)


def test_window_is_1024():
    assert WINDOW == 1024
    window = ReplayWindow()
    window.mark(2000)
    assert window.fresh(2000 - WINDOW + 1)
    assert not window.fresh(2000 - WINDOW)


def test_fresh_does_not_mark():
    window = ReplayWindow()
    assert window.fresh(3) and window.fresh(3)
    assert window.top == -1


def test_large_jump_clears_the_bitmap():
    window = ReplayWindow()
    window.mark(1)
    window.mark(1 + 10 * WINDOW)
    assert window.fresh(1 + 10 * WINDOW - 1)
    assert not window.fresh(1 + 10 * WINDOW)
