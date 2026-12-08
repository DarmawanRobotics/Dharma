"""The pose kept over a short odometry restart (dock.enabled, mode topic), or reset with why."""

from __future__ import annotations

import time

import pytest

rclpy = pytest.importorskip('rclpy')

from dock_rig import DOCKED, rigs  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402

from dharma_interfaces.msg import LocalizationStatus  # noqa: E402
from dharma_localization.core.carry import RESTART_ERROR  # noqa: E402
from dharma_utils.math import Pose2D  # noqa: E402
from dharma_utils.testing import wait_for  # noqa: E402


@pytest.fixture
def rig(request, tmp_path):
    """Start rigs for this test."""
    with rigs(request.node.name, tmp_path) as make:
        yield make


def restart_driver(r, silent: float):
    """Silence the odometry, start it over at the identity, then send odometry/restarted."""
    r.driver.silent = True
    time.sleep(silent)
    r.driver.restart()
    carry = r.node.dock.carry
    assert wait_for(lambda: carry.open is None and resumed(r), 3.0)
    r.restarts.publish(Empty())


def resumed(r) -> bool:
    odom_base = r.node.odom_base()
    return odom_base is not None and odom_base.distance(Pose2D()) < 1e-9


def test_a_short_restart_keeps_the_pose_until_it_docks(rig):
    r = rig(pose=DOCKED)
    assert r.wait_source('dock')
    r.driver.say('idle')
    assert wait_for(lambda: r.node.dock.pile.episode is None, 3.0)
    before = r.base()
    restart_driver(r, 1.0)
    assert r.wait_source('carried_over')
    assert r.base().distance(before) < 0.01  # continuous on the new odometry
    assert r.node.localizer.estimator.map_odom.distance(Pose2D()) > 1.0
    assert wait_for(lambda: r.message().endswith('): dock to re-anchor'), 3.0)
    assert r.message().startswith('pose carried over an odometry restart (gap ')
    (warning,) = r.records.find('pose carried over an odometry restart')
    assert 0.5 <= warning.fields['gap_sec'] <= 1.2 and warning.fields['speed'] < 0.05
    assert r.records.find('carried_over') and not r.records.find(RESTART_ERROR)
    r.driver.say('charging')
    assert r.wait_source('dock') and r.at(DOCKED)


@pytest.mark.parametrize('case', ['gap', 'moving', 'not_localized'])
def test_a_restart_that_cannot_carry_resets_with_the_reason(rig, case):
    params = {'dock__carry_max_gap_sec': 0.6} if case == 'gap' else {}
    r = rig(word='idle', pose=DOCKED, **params)
    assert wait_for(lambda: r.message().startswith('not localized: lab has a docked pose'), 5.0)
    if case != 'not_localized':
        r.estimate(DOCKED)
        assert r.wait_source('pose_estimate')
    if case == 'moving':
        r.driver.speed = 1.0
        time.sleep(0.8)
    restart_driver(r, 1.45 if case == 'gap' else 1.0)
    why = {
        'gap': 'is longer than dock.carry_max_gap_sec (0.6 s)',
        'moving': 'm/s at the restart',
        'not_localized': 'not localized before the restart',
    }[case]
    assert wait_for(lambda: r.records.find(RESTART_ERROR), 3.0)
    reason = r.records.find(RESTART_ERROR)[0].fields['not_carried']
    assert why in reason and (case != 'moving' or reason.startswith('moving 1.0'))
    assert wait_for(lambda: r.status.last.state == LocalizationStatus.NONE, 3.0)
    assert wait_for(lambda: f'(not carried over: {reason})' in r.message(), 3.0)
    assert r.message().startswith('odometry restarted: localize again')
    assert r.source() == '' and not r.records.find('carried_over')
