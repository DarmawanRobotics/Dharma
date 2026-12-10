"""The mux with field.pivot_min_rate: a handheld turn in place goes out fast, REMOTE only."""

from __future__ import annotations

import math
import time

from conftest import N, twist
import pytest

from dharma_utils.testing import wait_for

PIVOT = {'field.pivot_min_rate': 0.6}


def drive(rig, pub, msg, seconds: float = 0.3):
    start = len(rig.out.messages)
    rig.stream(pub, msg, seconds)
    time.sleep(0.05)
    return rig.outputs_since(start)[-1]


def remote(rig):
    """Switch to the handheld source and re-arm it with neutral commands."""
    rig.mode('remote', 'handheld')
    pub = rig.remote['handheld']
    assert wait_for(lambda: rig.stream(pub, twist(), 0.1) or rig.last_status().armed, 3.0)
    return pub


def test_a_handheld_pivot_goes_out_at_pivot_min_rate_and_nav_is_untouched(make_rig):
    rig = make_rig(**PIVOT)
    pub = remote(rig)
    assert drive(rig, pub, twist(wz=0.27)).angular.z == pytest.approx(0.6)
    assert drive(rig, pub, twist(wz=-0.27)).angular.z == pytest.approx(-0.6)
    moving = drive(rig, pub, twist(0.1, wz=0.27))  # steering: as sent
    assert moving.linear.x == pytest.approx(0.1) and moving.angular.z == pytest.approx(0.27)
    rig.mode('auto')
    assert drive(rig, rig.nav, twist(wz=0.27)).angular.z == pytest.approx(0.27)


def test_off_by_default(make_rig):
    rig = make_rig()
    assert drive(rig, remote(rig), twist(wz=0.27)).angular.z == pytest.approx(0.27)


def test_the_field_still_stops_a_raised_pivot(make_rig):
    rig = make_rig(**PIVOT)
    # a point just beside the front-left corner (0.40, 0.28) of the default footprint
    angle = math.radians(37.5)
    rig.ranges[int((angle + math.pi) // (2 * math.pi / N))] = 0.47
    time.sleep(0.3)
    pub = remote(rig)
    assert drive(rig, pub, twist(wz=0.27)).angular.z == 0.0  # a left turn sweeps into it
    assert drive(rig, pub, twist(wz=-0.27)).angular.z == pytest.approx(-0.6)  # away from it
