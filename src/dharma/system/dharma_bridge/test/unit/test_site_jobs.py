"""load_site and mapping_stop jobs, the holds of jobs: with fake clients (no ROS graph)."""

from __future__ import annotations

from types import SimpleNamespace

from dharma_bridge.utils.clients import Clients
from dharma_bridge.utils.site_jobs import HOLD_CHANGE, HOLD_TAGS, Holds, LoadJob, StopJob, quietly

TIMEOUTS = (65.0, 2.0)


class Future:
    def __init__(self):
        self.value = None

    def done(self):
        return self.value is not None

    def result(self):
        return self.value

    def cancel(self):
        pass


class Client:
    def __init__(self, ready):
        self.ready, self.requests, self.futures = ready, [], []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        self.futures.append(Future())
        return self.futures[-1]


class Node:
    def __init__(self, *missing):
        self.missing, self.clients = missing, {}

    def create_client(self, _srv, name):
        self.clients[name] = Client(name not in self.missing)
        return self.clients[name]

    def answer(self, name: str, success: bool = True, message: str = ''):
        self.clients[name].futures[-1].value = SimpleNamespace(success=success, message=message)

    def called(self) -> list:
        return [name for name, client in self.clients.items() if client.requests]


def load(node, origin=False, active=False, loaded=None):
    return LoadJob(Clients(node), 'mall_b', origin, TIMEOUTS, 0.0, load=not active, loaded=loaded)


def test_load_without_origin():
    node, seen = Node(), []
    job = load(node, loaded=seen.append)
    assert job.poll(0.1) is None and node.clients['site/load'].requests[0].site == 'mall_b'
    node.answer('site/load', True, 'loaded mall_b: map, 2 tags, 4 routes')
    assert job.poll(0.2) == (True, 'loaded mall_b', {'site': 'mall_b', 'localized': False})
    assert seen == ['mall_b'] and node.called() == ['site/load']


def test_load_waits_the_long_timeout():
    node = Node()
    job = load(node)
    assert job.poll(64.9) is None
    assert job.poll(65.0) == (False, 'site/load did not answer', None)


def test_load_fails_cleaned():
    node, seen = Node(), []
    job = load(node, origin=True, loaded=seen.append)
    node.answer('site/load', False, "no site 'mall_b' in /home/u/dharma/map\nsecond line")
    assert job.poll(0.1) == (False, "no site 'mall_b' in map", None)
    assert seen == [] and node.called() == ['site/load']


def test_load_without_the_site_manager():
    job = load(Node('site/load'))
    assert job.poll(0.0) == (False, 'site/load is not available', None)


def test_load_then_origin():
    node, seen = Node(), []
    job = load(node, origin=True, loaded=seen.append)
    node.answer('site/load')
    assert job.poll(0.1) is None and seen == ['mall_b']  # active before the origin answers
    node.answer('localization/assume_origin', True, 'origin at the current pose')
    assert job.poll(0.2) == (
        True,
        'loaded mall_b, localized at its start point',
        {'site': 'mall_b', 'localized': True},
    )


def test_load_then_origin_fails():
    node = Node()
    job = load(node, origin=True)
    node.answer('site/load')
    assert job.poll(0.1) is None
    node.answer('localization/assume_origin', False, 'no odometry in /robot/odom yet')
    assert job.poll(0.2) == (
        True,
        'loaded mall_b, not localized: no odometry in odom yet',
        {'site': 'mall_b', 'localized': False},
    )


def test_load_then_origin_missing_or_silent():
    node = Node('localization/assume_origin')
    job = load(node, origin=True)
    node.answer('site/load')
    assert job.poll(0.1) == (
        True,
        'loaded mall_b, not localized: localization/assume_origin is not available',
        {'site': 'mall_b', 'localized': False},
    )
    node = Node()
    job = load(node, origin=True)
    node.answer('site/load')
    assert job.poll(0.1) is None
    assert (
        job.poll(3.0)[1]
        == 'loaded mall_b, not localized: localization/assume_origin did not answer'
    )


def test_active_site_origin_only():
    node, seen = Node(), []
    job = load(node, origin=True, active=True, loaded=seen.append)
    assert node.called() == ['localization/assume_origin']
    node.answer('localization/assume_origin')
    assert job.poll(0.1) == (
        True,
        'mall_b localized at its start point',
        {'site': 'mall_b', 'localized': True},
    )
    assert seen == []
    node = Node()
    job = load(node, origin=True, active=True)
    node.answer('localization/assume_origin', False, 'not now')
    assert job.poll(0.1) == (False, 'not now', None)
    job = load(Node('localization/assume_origin'), origin=True, active=True)
    assert job.poll(0.0) == (False, 'localization/assume_origin is not available', None)


def test_stop_with_save():
    node = Node()
    job = StopJob(Clients(node), 'mall_b', True, 2.0, 0.0)
    assert node.called() == ['mapping/save'] and job.poll(0.1) is None
    node.answer('mapping/save', True, 'saved /home/u/map/mall_b/map.yaml: 10x10, 12 m2')
    assert job.poll(0.2) is None and node.called() == ['mapping/save', 'mapping/stop']
    node.answer('mapping/stop', True, 'mapping stopped')
    assert job.poll(0.3) == (
        True,
        'map of mall_b saved, mapping stopped',
        {'site': 'mall_b', 'saved': True},
    )


def test_stop_after_a_failed_save():
    node = Node()
    job = StopJob(Clients(node), 'mall_b', True, 2.0, 0.0)
    node.answer('mapping/save', False, 'cannot save in /home/u/map/mall_b: [Errno 28] full')
    assert job.poll(0.1) == (False, 'cannot save in mall_b: [Errno 28] full', None)
    assert node.called() == ['mapping/save']  # mapping goes on


def test_stop_without_save():
    node = Node()
    job = StopJob(Clients(node), 'mall_b', False, 2.0, 0.0)
    node.answer('mapping/stop', True, 'mapping stopped (grid mapper not running)')
    assert job.poll(0.1) == (
        True,
        'mapping stopped (grid mapper not running)',
        {'site': 'mall_b', 'saved': False},
    )
    assert node.called() == ['mapping/stop']


def test_stop_while_not_mapping():
    node = Node()
    job = StopJob(Clients(node), None, True, 2.0, 0.0)  # nothing to save
    node.answer('mapping/stop', True, 'not mapping')
    assert job.poll(0.1) == (True, 'not mapping', {'site': '', 'saved': False})
    assert node.called() == ['mapping/stop']
    job = StopJob(Clients(Node('mapping/stop')), None, False, 2.0, 0.0)
    assert job.poll(0.0) == (False, 'mapping/stop is not available', None)


def test_stop_waits_as_long_as_it_is_told():
    node = Node()
    job = StopJob(Clients(node), 'mall_b', True, 65.0, 0.0)  # the site manager may be slow
    assert job.poll(10.0) is None  # past commands.call_timeout_sec
    node.answer('mapping/save', True, 'saved')
    assert job.poll(20.0) is None
    node.answer('mapping/stop', True, 'mapping stopped')
    assert job.poll(30.0)[1] == 'map of mall_b saved, mapping stopped'


def test_a_stop_with_save_ends_within_its_timeout():
    node = Node()
    job = StopJob(Clients(node), 'mall_b', True, 65.0, 0.0)
    node.answer('mapping/save', True, 'saved')
    assert job.poll(30.0) is None and node.called() == ['mapping/save', 'mapping/stop']
    assert job.poll(62.0) is None
    assert job.poll(62.6) == (False, 'mapping/stop did not answer', None)
    alone = StopJob(Clients(Node()), 'mall_b', False, 65.0, 0.0)
    assert alone.poll(64.0) is None and alone.poll(65.1)[0] is False


def test_a_hold_lasts_until_its_job_ends_or_its_deadline():
    holds = Holds()
    token = holds.begin(HOLD_CHANGE, 0.0, 68.0)
    assert holds.held(HOLD_CHANGE, 1.0) and not holds.held(HOLD_TAGS, 1.0)
    assert not holds.held(HOLD_CHANGE, 68.0)  # a job that never ends holds no longer
    holds.end(HOLD_CHANGE, token)
    assert not holds.held(HOLD_CHANGE, 1.0)


def test_an_older_job_lifts_no_newer_hold():
    holds = Holds()
    older = holds.begin(HOLD_TAGS, 0.0, 66.0)
    newer = holds.begin(HOLD_TAGS, 1.0, 66.0)
    holds.end(HOLD_TAGS, older)
    assert holds.held(HOLD_TAGS, 2.0)
    holds.end(HOLD_TAGS, newer)
    assert not holds.held(HOLD_TAGS, 2.0)


def test_a_job_polled_quietly_lifts_its_hold_when_it_ends():
    node, holds, ended = Node(), Holds(), []
    token = holds.begin(HOLD_CHANGE, 0.0, 68.0)
    job = load(node)

    def end(ok: bool):
        ended.append(ok)
        holds.end(HOLD_CHANGE, token)

    holds.track(token, job, end)
    ((kept, kept_end),) = holds.jobs()  # what a session end hands on, unanswered
    poll = quietly(kept_end)
    assert kept is job and poll(kept, 1.0) is False and holds.held(HOLD_CHANGE, 1.0)
    node.answer('site/load', True, 'loaded mall_b')
    assert poll(kept, 2.0) is True
    assert ended == [True] and not holds.held(HOLD_CHANGE, 2.0) and holds.jobs() == []
