"""E-stop job: request at once, engage service after 200 ms, positive only when confirmed."""

from __future__ import annotations

from dharma_bridge.core.estop import DONE, ENGAGE, FAILED, WAIT, EstopJob


def test_confirmed_at_once():
    job = EstopJob(7, 10.0)
    assert job.poll(10.05, engaged=True) == DONE


def test_engage_service_after_200_ms_once():
    job = EstopJob(7, 10.0)
    assert job.poll(10.1, engaged=False) == WAIT
    assert job.poll(10.25, engaged=False) == ENGAGE
    assert job.poll(10.3, engaged=False) == WAIT
    assert job.poll(10.4, engaged=True) == DONE


def test_fails_after_one_second():
    job = EstopJob(7, 10.0)
    job.poll(10.25, engaged=False)
    assert job.poll(10.99, engaged=False) == WAIT
    assert job.poll(11.0, engaged=False) == FAILED


def test_engage_even_when_polled_late():
    job = EstopJob(7, 10.0)
    assert job.poll(10.5, engaged=False) == ENGAGE
    assert job.poll(11.0, engaged=False) == FAILED


def test_release_only_own_reasons():
    from dharma_bridge.core.estop import release_refusal

    assert release_refusal(('handheld',), 'handheld') is None
    assert release_refusal((), 'handheld') is None
    assert release_refusal(('handheld', 'service'), 'handheld') == (
        'e-stop also engaged by: service; release it there'
    )
    assert release_refusal(('hardware e-stop',), 'handheld') == (
        'e-stop also engaged by: hardware e-stop; release it there'
    )
