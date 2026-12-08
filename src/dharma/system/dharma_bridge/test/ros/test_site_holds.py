"""What holds a site: every docking phase, and a site change or record_tags past a session end."""

from __future__ import annotations

import time

from dock_fakes import FakeDocking
import pytest
from rig import PASSWORD
from site_fakes import SiteStack

from dharma_bridge.core.docking import WORDS
from dharma_bridge.core.sites import CHANGING, DOCKING, TAGS
from dharma_bridge.core.types import TypeId
from dharma_interfaces.msg import DockingStatus
from dharma_utils.testing import wait_for

CHANGES = (
    ('load_site', {'site': 'mall_b'}),
    ('mapping_start', {'site': 'mall_c'}),
    ('rename_site', {'site': 'mall_b', 'to': 'mall_c'}),
    ('delete_site', {'site': 'mall_b'}),
)
# charging point docking, then tag docking: phases in which neither control/status (no docking
# source while docking_node sends nothing) nor a charge_state need show anything
PHASES = (
    'GOING',
    'ALIGNING',
    'PROGRAM',
    'DOCKED',
    'UNDOCKING',
    'SETTLING',
    'ENGAGING',
    'CHARGING',
)


@pytest.fixture
def make(ros, request, tmp_path):
    made = []
    name = f'h{abs(hash(request.node.name)) % 10**8}'

    def build(**options) -> SiteStack:
        made.append(SiteStack(name, tmp_path, **options))
        return made[-1]

    yield build
    for stack in made:
        stack.close()


def docking_word(stack) -> str:
    """Return the docking/status word the bridge has now ('' none or stale)."""
    view = stack.rig.node._commands.docking.view(time.monotonic())
    return view.state if view is not None else ''


def free(stack) -> bool:
    """Return True once the busy rule lets a site change through."""
    return stack.sites.busy(time.monotonic()) is None


def reconnect(stack):
    """Return a new session of the handheld, back after a Wi-Fi drop: the live one ends."""
    rig, agreed = stack.rig, []
    pad = rig.handheld()
    time.sleep(0.3)  # past the link's gap between two handshakes of one address
    rig.send(pad.startdt())

    def handshake(datagrams) -> bool:  # the old session's state keeps coming meanwhile
        agreed.extend(d for d in datagrams if pad.accept(d))
        datagrams.clear()
        return bool(agreed)

    rig.receive(2.0, until=handshake)
    assert agreed, 'no handshake answer'
    rig.send(pad.session_open(PASSWORD))
    rig.expect(pad, TypeId.C_SO_NA_1)
    return pad


def test_every_docking_phase_holds_the_site(make):
    stack = make()
    docking = FakeDocking(stack.rig)
    pad = stack.connect()
    stack.navigation('GOAL_REACHED')  # e.g. the settle after the planner arrived
    cid = 0
    for phase in PHASES:
        docking.set(getattr(DockingStatus, phase), 'docking')
        assert wait_for(lambda word=WORDS[phase]: docking_word(stack) == word, 2.0), phase
        for name, args in CHANGES:
            cid += 1
            refused = {'ok': False, 'id': cid, 'msg': DOCKING}
            assert stack.run(pad, cid, name, args) == refused, (phase, name)
    assert stack.manager.calls == []
    assert not stack.rig.node._inputs.control.docking_source  # docking/status alone said so
    docking.set(DockingStatus.FAILED, 'gave up')
    assert wait_for(lambda: free(stack), 2.0)
    assert stack.run(pad, 99, 'load_site', {'site': 'mall_b'})['msg'] == 'loaded mall_b'


def test_a_session_end_leaves_the_site_change_running(make):
    stack = make()
    manager = stack.manager
    manager.hold('site/load')
    pad = stack.connect()
    stack.rig.send(pad.command(1, 'load_site', {'site': 'mall_b', 'origin': True}))
    assert wait_for(lambda: manager.calls == [('site/load', 'mall_b')], 3.0)
    pad = reconnect(stack)  # its old session ends with the answer of the load
    assert stack.run(pad, 1, 'delete_site', {'site': 'mall_b'})['msg'] == CHANGING
    manager.release('site/load')
    # the load runs to its end unanswered, the start point the operator asked for too
    assert wait_for(lambda: ('localization/assume_origin',) in manager.calls, 3.0)
    assert wait_for(lambda: free(stack), 2.0)  # not a minute later
    assert stack.sites.site == 'mall_b'
    assert stack.run(pad, 2, 'delete_site', {'site': 'mall_a'})['msg'] == 'deleted mall_a'


def test_a_session_end_leaves_record_tags_running(make):
    stack = make()
    manager = stack.manager
    manager.hold('localization/record_tags')
    pad = stack.connect()
    stack.rig.send(pad.command(1, 'record_tags'))
    assert wait_for(lambda: manager.calls == [('localization/record_tags',)], 3.0)
    pad = reconnect(stack)
    assert stack.run(pad, 1, 'load_site', {'site': 'mall_b'})['msg'] == TAGS
    manager.release('localization/record_tags')
    assert wait_for(lambda: free(stack), 2.0)
    assert stack.run(pad, 2, 'load_site', {'site': 'mall_b'})['msg'] == 'loaded mall_b'
