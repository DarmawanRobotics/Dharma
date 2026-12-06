"""In-process test of site_manager_node against fake localization and grid mapper services."""

from __future__ import annotations

import itertools
import os
import time

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from dharma_interfaces.msg import LocalizationStatus, SiteStatus, SiteTags
from dharma_interfaces.srv import ListSites, LoadFile, LoadSite, StartMapping
from dharma_mapping.core import map_io
from dharma_mapping.site_manager_node import SiteManagerNode
from dharma_utils.io import write_text_atomic
from dharma_utils.ros import LATCHED, DharmaNode, compat
from dharma_utils.testing import Collector, Spinner, wait_for

NAMES = itertools.count()


class FakeRobot:
    """Fake localization and grid mapper services that record their calls."""

    def __init__(self, node, sites_dir):
        self.node, self.sites_dir = node, sites_dir
        self.calls = []
        self.localize_ok = False
        self.stop_delay = 0.0
        self.status = node.create_publisher(LocalizationStatus, 'localization/status', LATCHED)
        self.set_status(LocalizationStatus.NONE, '')
        group = ReentrantCallbackGroup()
        for srv, name, handler in (
            (LoadFile, 'localization/load_tags', self.load_tags),
            (Trigger, 'localization/assume_origin', self.assume_origin),
            (Trigger, 'localization/reset', self.reset),
            (Trigger, 'localization/start', self.localize),
            (StartMapping, 'grid_mapper/start', self.mapper_start),
            (Trigger, 'grid_mapper/stop', self.mapper_stop),
            (LoadSite, 'grid_mapper/save', self.mapper_save),
            (LoadSite, 'grid_mapper/load', self.mapper_load),
        ):
            node.create_service(srv, name, handler, callback_group=group)

    def set_status(self, state, source):
        self.status.publish(LocalizationStatus(state=state, source=source))

    def names(self):
        return [c[0] for c in self.calls]

    def load_tags(self, request, response):
        self.calls.append(('load_tags', request.path, request.create))
        if request.create and not os.path.exists(request.path):
            with open(request.path, 'w') as f:
                f.write('{}')
        response.success, response.message = True, 'ok'
        return response

    def assume_origin(self, request, response):
        self.calls.append(('assume_origin',))
        self.set_status(LocalizationStatus.LOCALIZED, 'origin')
        response.success = True
        return response

    def reset(self, request, response):
        self.calls.append(('reset',))
        self.set_status(LocalizationStatus.NONE, '')
        response.success = True
        return response

    def localize(self, request, response):
        self.calls.append(('localize',))
        response.success = self.localize_ok
        response.message = 'tag base_map' if self.localize_ok else 'no fresh detection'
        if self.localize_ok:
            self.set_status(LocalizationStatus.LOCALIZED, 'tag:base_map')
        return response

    def mapper_start(self, request, response):
        self.calls.append(('mapper_start', request.site, request.reset))
        response.success = True
        return response

    def mapper_stop(self, request, response):
        self.calls.append(('mapper_stop',))
        time.sleep(self.stop_delay)
        response.success = True
        return response

    def mapper_save(self, request, response):
        self.calls.append(('mapper_save', request.site))
        data = np.zeros((20, 30), dtype=np.int8)
        data[0, :] = 100
        map_io.save_map(
            os.path.join(self.sites_dir, request.site), map_io.GridMap(data, 0.1, -1, -1)
        )
        response.success, response.message = True, 'saved'
        return response

    def mapper_load(self, request, response):
        self.calls.append(('mapper_load', request.site))
        response.success = True
        return response


def write_site(
    sites_dir,
    site,
    tags='{"base_map": {"x": 0, "y": 0, "z": 0, "qx": 0, "qy": 0, "qz": 0, "qw": 1}}',
):
    root = os.path.join(sites_dir, site)
    os.makedirs(os.path.join(root, 'routes'), exist_ok=True)
    data = np.zeros((10, 10), np.int8)
    map_io.save_map(root, map_io.GridMap(data, 0.05, 0.0, 0.0))
    with open(os.path.join(root, 'tags.json'), 'w') as f:
        f.write(tags)
    return root


class Rig:
    def __init__(self, tmp_path, namespace='', **params):
        compat.init()
        self.closed = False
        self.sites = str(tmp_path / 'sites')
        os.makedirs(self.sites, exist_ok=True)
        defaults = {
            'sites_dir': self.sites,
            'state_file': str(tmp_path / 'state' / 'site'),
            'service_timeout_sec': 1.0,
            'refresh_sec': 0.5,
        }
        overrides = [Parameter(k, value=v) for k, v in {**defaults, **params}.items()]
        self.helper = DharmaNode(f'site_test_helper_{next(NAMES)}', namespace=namespace)
        self.robot = FakeRobot(self.helper, self.sites)
        self.node = SiteManagerNode(namespace=namespace, parameter_overrides=overrides)
        self.status = Collector(self.helper, SiteStatus, 'site/status', LATCHED)
        self.maps = Collector(self.helper, OccupancyGrid, 'map', LATCHED)
        self.root_maps = Collector(self.helper, OccupancyGrid, '/map', LATCHED)
        self.tags = Collector(self.helper, SiteTags, 'site/tags', LATCHED)
        executor = MultiThreadedExecutor(num_threads=6)
        executor.add_node(self.node)
        executor.add_node(self.helper)
        self.spinner = Spinner(executor)

    def call(self, srv, name, request, timeout=10.0):
        return self.spinner.call(self.helper.create_client(srv, name), request, timeout)

    def start(self, site, reset=False):
        return self.call(
            StartMapping, 'mapping/start', StartMapping.Request(site=site, reset=reset)
        )

    def trigger(self, name):
        return self.call(Trigger, name, Trigger.Request())

    def close(self):
        if self.closed:  # Foxy raises on a second destroy_node
            return
        self.closed = True
        self.spinner.stop()
        self.node.destroy_node()
        self.helper.destroy_node()
        compat.try_shutdown()


@pytest.fixture
def make_rig(tmp_path):
    rigs = []

    def make(namespace='', **params):
        rigs.append(Rig(tmp_path, namespace, **params))
        return rigs[-1]

    yield make
    for r in rigs:
        r.close()


def test_new_site_is_mapped_saved_and_published(make_rig):
    rig = make_rig()
    started = rig.start('lobby', reset=True)
    assert started.success, started.message
    names = rig.robot.names()
    assert names.index('load_tags') < names.index('assume_origin') < names.index('mapper_start')
    assert ('mapper_start', 'lobby', True) in rig.robot.calls
    assert wait_for(lambda: rig.status.last.mapping and rig.status.last.site == 'lobby', 3.0)
    assert not rig.start('hall').success  # already mapping
    assert not rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    saved = rig.trigger('mapping/save')
    assert saved.success, saved.message
    assert ('mapper_save', 'lobby') in rig.robot.calls
    assert rig.trigger('mapping/stop').success
    assert wait_for(lambda: rig.maps.last is not None and rig.maps.last.info.width == 30, 3.0)
    status = rig.status.last
    assert status.has_map and not status.mapping and status.sites == ['lobby']
    listed = rig.call(ListSites, 'site/list', ListSites.Request())
    assert listed.sites == ['lobby'] and listed.active == 'lobby'
    # the frame adopted for the new site counts while localization lasts
    resumed = rig.start('lobby')
    assert resumed.success, resumed.message
    assert ('mapper_load', 'lobby') in rig.robot.calls and 'localize' not in rig.robot.names()


def test_origin_at_boot_does_not_continue_an_existing_site(make_rig):
    """#9: a remembered site with a map is not continued on an 'origin' localization."""
    rig = make_rig()
    write_site(rig.sites, 'lobby')
    rig.close()
    rig = make_rig(site='lobby')
    assert wait_for(lambda: rig.status.last and 'loaded lobby' in rig.status.last.message, 5.0)
    rig.robot.set_status(LocalizationStatus.LOCALIZED, 'origin')
    time.sleep(0.3)
    refused = rig.start('lobby')
    assert not refused.success and 'tags' in refused.message
    assert 'localize' in rig.robot.names() and 'mapper_start' not in rig.robot.names()
    assert os.path.exists(os.path.join(rig.sites, 'lobby', 'map.yaml'))  # nothing archived
    rig.robot.localize_ok = True
    continued = rig.start('lobby')
    assert continued.success, continued.message
    assert ('mapper_start', 'lobby', False) in rig.robot.calls


def test_reset_archives_only_when_it_can_start(make_rig):
    """#13: missing services refuse before archiving; reset archives even the active site."""
    rig = make_rig()
    root = write_site(rig.sites, 'lobby')
    for name in list(rig.helper.services):
        if name.srv_name.endswith('grid_mapper/start'):
            rig.helper.destroy_service(name)
    refused = rig.start('lobby', reset=True)
    assert not refused.success and 'nothing changed' in refused.message
    assert os.path.exists(os.path.join(root, 'map.yaml'))
    assert not [n for n in os.listdir(root) if n.startswith('backup')]


def test_reset_archives_into_unique_directories(make_rig):
    rig = make_rig()
    root = write_site(rig.sites, 'lobby')
    for _ in range(2):
        assert rig.start('lobby', reset=True).success
        assert rig.trigger('mapping/save').success
        assert rig.trigger('mapping/stop').success
    backups = sorted(n for n in os.listdir(root) if n.startswith('backup'))
    assert len(backups) == 2
    assert os.path.exists(os.path.join(root, backups[0], 'map.yaml'))
    assert os.path.exists(os.path.join(root, backups[1], 'map.yaml'))


def test_timed_out_stop_is_a_failure(make_rig):
    """#4: a mapper that does not confirm the stop keeps the session (site/load refused)."""
    rig = make_rig()
    assert rig.start('lobby', reset=True).success
    rig.robot.stop_delay = 2.0
    stopped = rig.trigger('mapping/stop')
    assert not stopped.success and 'timed out' in stopped.message
    assert rig.node.mapping
    rig.robot.stop_delay = 0.0
    assert rig.trigger('mapping/stop').success


def test_corrupt_site_files_do_not_crash_the_boot(make_rig):
    """#7: broken tags and map are notes in the status; the node keeps running."""
    rig = make_rig()
    root = write_site(rig.sites, 'lobby', tags='{broken')
    with open(os.path.join(root, 'map.pgm'), 'wb') as f:
        f.write(b'junk')
    rig.close()
    rig = make_rig(site='lobby')
    loaded = lambda: rig.status.last and 'loaded lobby' in rig.status.last.message  # noqa: E731
    assert wait_for(loaded, 5.0)
    status = rig.status.last
    assert not status.has_map and status.tags == 0
    assert 'map not loaded' in status.message and 'tags.json' in status.message
    assert rig.call(ListSites, 'site/list', ListSites.Request()).active == 'lobby'


def test_site_load_switches_and_resets_localization(make_rig):
    rig = make_rig()
    write_site(rig.sites, 'lobby')
    write_site(rig.sites, 'hall')
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='hall')).success
    assert rig.robot.names().count('reset') == 2
    tags = [c for c in rig.robot.calls if c[0] == 'load_tags']
    assert tags[-1][1] == os.path.join(rig.sites, 'hall', 'tags.json') and not tags[-1][2]
    for bad in ('../hall', 'missing', ''):
        assert not rig.call(LoadSite, 'site/load', LoadSite.Request(site=bad)).success
    for bad in ('../hall', 'Hall', ''):
        assert not rig.start(bad).success


DECLARED = (
    '{"base_map": {"id": 0, "family": "tag36h11", "size": 0.16,'
    ' "x": 0, "y": 0, "z": 0, "qx": 0, "qy": 0, "qz": 0, "qw": 1},'
    ' "dock_7": {"id": 7, "family": "aruco_4x4_50", "size": %s, "role": "dock"}}'
)


def frames_of(msg):
    return {t.frame: (t.id, t.family, round(t.size, 3), t.role) for t in msg.tags}


def test_site_tags_are_latched_after_site_load(make_rig):
    """A9: site/tags carries every declared tag of the active site, surveyed or not."""
    rig = make_rig()
    assert rig.tags.wait(1, 5.0) and rig.tags.last.site == '' and not rig.tags.last.tags
    write_site(rig.sites, 'lobby', tags=DECLARED % '0.1')
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    late = Collector(rig.helper, SiteTags, 'site/tags', LATCHED)  # joins after the load
    assert wait_for(lambda: late.last is not None and late.last.site == 'lobby', 5.0)
    assert frames_of(late.last) == {
        'base_map': (0, 'tag36h11', 0.16, ''),
        'dock_7': (7, 'aruco_4x4_50', 0.1, 'dock'),
    }


def test_changed_declaration_republishes(make_rig):
    rig = make_rig()
    root = write_site(rig.sites, 'lobby', tags=DECLARED % '0.1')
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    assert wait_for(lambda: rig.tags.last.site == 'lobby', 5.0)
    count = len(rig.tags.messages)
    with open(os.path.join(root, 'tags.json'), 'w') as f:
        f.write(DECLARED % '0.12')
    assert wait_for(lambda: frames_of(rig.tags.last)['dock_7'][2] == 0.12, 5.0)
    time.sleep(1.2)  # two more refreshes of an unchanged file publish nothing
    assert len(rig.tags.messages) == count + 1


def test_tag_without_size_is_named_in_the_status(make_rig):
    rig = make_rig()
    write_site(rig.sites, 'lobby', tags='{"dock_7": {"id": 7, "family": "aruco_4x4_50"}}')
    loaded = rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby'))
    assert loaded.success
    assert "'dock_7'" in rig.status.last.message and 'size' in rig.status.last.message
    assert wait_for(lambda: rig.tags.last.site == 'lobby', 5.0)
    assert frames_of(rig.tags.last) == {'dock_7': (7, 'aruco_4x4_50', 0.0, '')}


def test_reset_keeps_the_declared_tags(make_rig):
    rig = make_rig()
    write_site(rig.sites, 'lobby', tags=DECLARED % '0.1')
    assert rig.start('lobby', reset=True).success
    assert wait_for(lambda: rig.tags.last.site == 'lobby', 5.0)
    assert frames_of(rig.tags.last)['dock_7'] == (7, 'aruco_4x4_50', 0.1, 'dock')


def test_tag_problems_at_runtime_are_reported_and_a_torn_file_keeps_the_tags(make_rig):
    """A role typo while the node runs is a note; an unreadable file keeps the last tags."""
    rig = make_rig()
    tags = os.path.join(write_site(rig.sites, 'lobby', tags=DECLARED % '0.1'), 'tags.json')
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    assert wait_for(lambda: rig.tags.last.site == 'lobby', 5.0)
    write_text_atomic(tags, (DECLARED % '0.1').replace('"dock"', '"Dock"'))
    assert wait_for(lambda: "'Dock' is unknown" in rig.status.last.message, 5.0)
    write_text_atomic(tags, '{"dock_7": {"id": 7,')  # an editor saving in place, caught midway
    assert wait_for(lambda: 'last declarations' in rig.status.last.message, 5.0)
    assert set(frames_of(rig.tags.last)) == {'base_map', 'dock_7'}
    write_text_atomic(tags, DECLARED % '0.1')
    assert wait_for(lambda: '(' not in rig.status.last.message, 5.0)  # no notes left
    # site/status and site/tags arrive on separate subscriptions, in either order
    assert wait_for(lambda: frames_of(rig.tags.last)['dock_7'][3] == 'dock', 5.0)


def test_map_is_published_under_the_namespace(make_rig):
    """A10: under a namespace the site map goes to <namespace>/map, not to the root /map."""
    rig = make_rig(namespace='/robot1')
    write_site(rig.sites, 'lobby')
    assert rig.call(LoadSite, 'site/load', LoadSite.Request(site='lobby')).success
    assert wait_for(lambda: rig.maps.last is not None, 3.0), 'no map on /robot1/map'
    assert rig.maps.last.info.width == 10
    assert rig.root_maps.last is None, 'the map went to the root /map'
