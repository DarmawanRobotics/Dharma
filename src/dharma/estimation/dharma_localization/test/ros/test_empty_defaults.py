"""Empty estimator frames and topics: the node keeps running and names what it misses."""

from __future__ import annotations

import pytest

rclpy = pytest.importorskip('rclpy')

from harness import Harness  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_utils.testing import wait_for  # noqa: E402

FRAMES = ('lio_odom_frame', 'lio_body_frame', 'imu_frame')


@pytest.fixture
def start(request, tmp_path):
    """Start the node with these overrides; the harness is closed at the end of the test."""
    started = []

    def run(overrides: dict) -> Harness:
        name = request.node.name
        values = {'sites_dir': str(tmp_path), 'leveling.window_sec': 0.3, **overrides}
        started.append(Harness(name, values))
        return started[-1]

    yield run
    for harness in started:
        harness.close()


def names_frames(msg) -> bool:
    """Return True for a NONE status whose message names every empty bridge frame."""
    return (
        msg is not None
        and msg.state == LocalizationStatus.NONE
        and all(frame in msg.message for frame in FRAMES)
    )


def names(msg, frame: str) -> bool:
    """Return True for a NONE status whose message names this frame parameter."""
    return msg is not None and msg.state == LocalizationStatus.NONE and frame in msg.message


def test_empty_bridge_frames_give_a_named_error_and_status_stays_none(start):
    loc = start(dict.fromkeys(FRAMES, ''))
    assert wait_for(lambda: names_frames(loc.status.last), 5.0)
    assert not loc.bridge_up(1.0)
    errors = loc.records.find('mode bridge cannot start: estimator frames empty')
    assert errors and set(errors[0].fields['missing']) == set(FRAMES)


def test_one_empty_frame_is_named_alone(start):
    loc = start({'imu_frame': ''})
    assert wait_for(lambda: names(loc.status.last, 'imu_frame'), 5.0)
    assert 'lio_odom_frame' not in loc.status.last.message


def test_empty_imu_topic_brings_the_bridge_up_unleveled_with_a_warning(start, capfd):
    """No IMU topic: leveling cannot happen, so the bridge does not wait for it (timeout 0)."""
    loc = start({'leveling.imu_topic': '', 'leveling.timeout_sec': 0.0})
    assert 'leveling off: leveling.imu_topic is empty' in capfd.readouterr().err  # at start
    assert loc.bridge_up()
    assert not loc.node.odometry.bridge.leveled


def test_empty_cloud_topic_turns_scan_matching_off_with_a_named_error(start, capfd):
    """Leveling is off so the bridge check does not depend on IMU timing."""
    overrides = {'scan_match.enabled': True, 'scan_match.cloud_topic': ''}
    loc = start({**overrides, 'leveling.enabled': False})
    assert 'scan matching off: scan_match.cloud_topic is empty' in capfd.readouterr().err
    assert loc.node.scan_input is None
    assert loc.bridge_up()
