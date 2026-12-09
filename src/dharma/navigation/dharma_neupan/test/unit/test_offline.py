"""NeuPAN on a kinematic S10 at 10 Hz: around a box in a 1.2 m corridor, and held when blocked."""

from __future__ import annotations

import os

import numpy as np
import pytest
from s10_sim import S10, box, corridor, drive, straight_route

from dharma_neupan.config import NeuPANConfig
from dharma_neupan.controller import NeuPANController
from dharma_neupan.planner import missing_libraries

LENGTH, WIDTH = 8.0, 1.2
CHECKPOINT = os.environ.get('DHARMA_NEUPAN_DUNE', '')  # empty: the packaged S10 model
# NeuPAN, torch and cvxpy are optional (pip, README): without them these tests skip. Not with a
# module-level importorskip: under ROS's launch_testing pytest plugin that skips the whole run.
WHY = ', '.join(missing_libraries()) if CHECKPOINT else NeuPANController.unavailable()
pytestmark = pytest.mark.skipif(bool(WHY), reason=f'NeuPAN not usable here: {WHY}')


@pytest.fixture(scope='module')
def controller():
    pytest.importorskip('torch')
    pytest.importorskip('neupan')  # installed but not importable (numpy, torch versions)
    return NeuPANController(NeuPANConfig(dune_checkpoint=CHECKPOINT), S10)


def report(name, run):
    ms = np.array([m for m in run.solve_ms if m is not None])
    unique = ms[np.r_[True, np.diff(ms) != 0]] if len(ms) else ms
    print(
        f'\n{name}: steps {len(run.poses)}, end x {run.poses[-1].x:.2f} y {run.poses[-1].y:.2f},'
        f' min clearance {run.min_clearance:.3f} m,'
        f' max |y| {max(abs(p.y) for p in run.poses):.2f},'
        f' solve ms mean {unique.mean():.1f} p95 {np.percentile(unique, 95):.1f}'
        f' max {unique.max():.1f} (n {len(unique)}), not ok {run.oks.count(False)}'
    )


def test_passes_a_box_blocking_part_of_the_corridor(controller):
    """A box from the right wall to 0.2 m right of the route: a 0.8 m gap for the 0.46 m body."""
    world = np.vstack((corridor(LENGTH, WIDTH), box(3.0, -WIDTH / 2.0, 3.4, -0.2)))
    run = drive(controller, straight_route(LENGTH), world, seconds=60.0,
                until=lambda p: p.x >= LENGTH - 0.3)  # fmt: skip
    report('box to 0.2 m right of the route (0.8 m gap)', run)
    assert run.min_clearance > 0.0, 'the body touched an obstacle'
    assert run.poses[-1].x >= LENGTH - 0.3, 'did not reach the end'


@pytest.mark.xfail(
    reason='a 0.6 m gap leaves 7 cm a side: NeuPAN stops before the box', strict=False
)
def test_passes_a_box_half_blocking_the_corridor(controller):
    """A box from the right wall to the route: the 0.6 m gap left is the body plus 7 cm a side."""
    world = np.vstack((corridor(LENGTH, WIDTH), box(3.0, -WIDTH / 2.0, 3.4, 0.0)))
    run = drive(controller, straight_route(LENGTH), world, seconds=40.0,
                until=lambda p: p.x >= LENGTH - 0.3)  # fmt: skip
    report('box half blocking (0.6 m gap)', run)
    assert run.min_clearance > 0.0, 'the body touched an obstacle'  # holds in any case
    assert run.poses[-1].x >= LENGTH - 0.3, 'did not reach the end'


def test_holds_in_a_blocked_corridor(controller):
    world = np.vstack((corridor(LENGTH, WIDTH), box(3.0, -WIDTH / 2.0, 3.4, WIDTH / 2.0)))
    run = drive(controller, straight_route(LENGTH), world, seconds=30.0)
    report('blocked corridor', run)
    assert run.min_clearance > 0.0, 'the body touched the box'
    last = run.poses[-50:]  # the last 5 s: standing, not pushing
    assert max(p.x for p in last) - min(p.x for p in last) < 0.05
    assert all(abs(c.vx) < 0.02 and abs(c.vy) < 0.02 for c in run.commands[-50:])
    assert run.poses[-1].x < 3.0 - S10.front, 'it never got past the box'
