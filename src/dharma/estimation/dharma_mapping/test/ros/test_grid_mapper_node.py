"""In-process test of grid_mapper_node: scans through TF into a grid, save and load by site."""

from __future__ import annotations

import itertools

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from dharma_interfaces.msg import MappingStatus
from dharma_interfaces.srv import LoadSite, StartMapping
from dharma_mapping.core import map_io, pgm
from dharma_mapping.grid_mapper_node import GridMapperNode
from dharma_mapping.utils.conversions import msg_grid
from dharma_utils.math import make_transform
from dharma_utils.ros import LATCHED, DharmaNode, compat
from dharma_utils.ros.pointcloud import xyz_cloud
from dharma_utils.testing import Collector, Spinner, wait_for

BASE_HEIGHT = 0.35
BODY_IN_BASE = (0.1, 0.0, 0.2)
NAMES = itertools.count()


def scan_points() -> np.ndarray:
    """A wall 3 m ahead, the floor and the robot's legs, in the body frame."""
    ys = np.arange(-1.5, 1.5, 0.02)
    wall = [(3.0, y, z) for y in ys for z in (0.1, 0.6)]  # z above the floor
    floor = [(x, 0.0, 0.0) for x in np.arange(1.0, 2.5, 0.05)]
    legs = [(0.2, 0.15, 0.15), (-0.2, -0.15, 0.15)]
    points = np.array(wall + floor + legs) - np.array(BODY_IN_BASE) - (0.0, 0.0, BASE_HEIGHT)
    return points.astype(np.float32)


def cell(grid: map_io.GridMap, x, y) -> int:
    resolution = round(grid.resolution, 6)
    col = int((x - grid.origin_x) // resolution)
    row = int((y - grid.origin_y) // resolution)
    return int(grid.data[row, col])


class Rig:
    """The mapper, a helper with TF and a scan source, spun in the background."""

    def __init__(self, sites_dir, cloud_topic='/cloud_registered_body'):
        compat.init()
        params = {
            'sites_dir': str(sites_dir),
            'cloud_topic': cloud_topic,
            'rate_hz': 10.0,
            'publish_hz': 5.0,
            'robot.base_height': BASE_HEIGHT,
        }
        self.node = GridMapperNode(
            parameter_overrides=[Parameter(k, value=v) for k, v in params.items()]
        )
        self.helper = DharmaNode(f'grid_mapper_test_{next(NAMES)}')
        self.helper.tf_out.send_static(
            [
                (make_transform((0.0, 0.0, 0.0)), 'map', 'odom'),
                (make_transform((0.0, 0.0, BASE_HEIGHT)), 'odom', 'base_link'),
                (make_transform(BODY_IN_BASE), 'base_link', 'body'),
            ]
        )
        self.grids = Collector(self.helper, OccupancyGrid, 'mapping/grid', LATCHED)
        self.status = Collector(self.helper, MappingStatus, 'mapping/status', LATCHED)
        clouds = self.helper.create_publisher(PointCloud2, '/cloud_registered_body', 5)
        points = scan_points()

        def publish():
            header = Header(frame_id='body', stamp=self.helper.get_clock().now().to_msg())
            clouds.publish(xyz_cloud(header, points))

        self.helper.create_timer(0.1, publish)
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(self.helper)
        self.spinner = Spinner(executor)

    def call(self, srv, name, request):
        return self.spinner.call(self.helper.create_client(srv, name), request)

    def start(self, site, reset=True):
        return self.call(
            StartMapping, 'grid_mapper/start', StartMapping.Request(site=site, reset=reset)
        )

    def stop(self):
        return self.call(Trigger, 'grid_mapper/stop', Trigger.Request())

    def save(self, site):
        return self.call(LoadSite, 'grid_mapper/save', LoadSite.Request(site=site))

    def load(self, site):
        return self.call(LoadSite, 'grid_mapper/load', LoadSite.Request(site=site))

    def close(self):
        self.spinner.stop()
        self.node.destroy_node()
        self.helper.destroy_node()
        compat.try_shutdown()


@pytest.fixture
def rig(tmp_path):
    (tmp_path / 'lobby').mkdir()
    (tmp_path / 'hall').mkdir()
    r = Rig(tmp_path)
    yield r
    r.close()


def test_scans_become_a_grid_saved_into_its_own_site(rig, tmp_path):
    """Walls occupied, floor and legs not; save goes only into the mapped site (#4, #12)."""
    assert not rig.save('lobby').success  # nothing mapped yet
    assert rig.start('lobby').success
    assert rig.status.wait(1)
    assert wait_for(lambda: rig.status.last.scans >= 4, 10.0), rig.status.last.message
    wall = lambda: rig.grids.last and cell(msg_grid(rig.grids.last), 3.02, 0.02) == 100  # noqa: E731
    assert wait_for(wall, 5.0), debug(rig)
    grid = msg_grid(rig.grids.last)
    assert rig.grids.last.header.frame_id == 'map'
    assert cell(grid, 1.52, 0.02) == pgm.FREE  # floor below the band
    assert cell(grid, 0.22, 0.17) != pgm.OCCUPIED  # own legs
    assert rig.status.last.active and rig.status.last.site == 'lobby'

    refused = rig.save('hall')
    assert not refused.success and 'belongs to lobby' in refused.message
    assert not (tmp_path / 'hall' / 'map.yaml').exists()
    for bad in ('../lobby', '/tmp/x', ''):
        assert not rig.save(bad).success
    saved = rig.save('lobby')
    assert saved.success, saved.message
    assert map_io.load_map(str(tmp_path / 'lobby')).width > 0
    assert rig.stop().success
    assert wait_for(lambda: not rig.status.last.active, 3.0)


def test_continue_needs_the_site_loaded(rig, tmp_path):
    """A grid of one site is never continued as another; load takes site names only."""
    data = np.zeros((20, 30), np.int8)
    data[0, :] = 100
    map_io.save_map(str(tmp_path / 'hall'), map_io.GridMap(data, 0.05, -1.0, -1.0))
    assert not rig.start('hall', reset=False).success  # the grid holds no site yet
    assert not rig.load('missing').success
    assert not rig.load('../hall').success
    loaded = rig.load('hall')
    assert loaded.success, loaded.message
    assert rig.start('hall', reset=False).success
    assert not rig.load('lobby').success  # not while mapping
    assert rig.stop().success
    resaved = rig.save('hall')
    assert resaved.success
    assert (tmp_path / 'hall' / 'map.yaml.bak').exists()  # the previous map is kept


@pytest.mark.parametrize('topic', ['', '   ', 'not a topic!'])
def test_empty_cloud_topic_refuses_to_map_and_names_the_parameter(tmp_path, topic):
    """An empty, blank or invalid cloud topic: start fails naming the parameter, start answers."""
    (tmp_path / 'lobby').mkdir()
    r = Rig(tmp_path, cloud_topic=topic)
    try:
        refused = r.start('lobby')
        assert not refused.success
        assert 'cloud_topic' in refused.message
        assert r.status.wait(1)
        assert not r.status.last.active
        assert not r.load('lobby').success  # no map yet; the services still answer
    finally:
        r.close()


def debug(rig) -> str:
    """Describe the last grid around the wall (assertion message)."""
    if rig.grids.last is None:
        return 'no grid published'
    grid = msg_grid(rig.grids.last)
    near = [cell(grid, 2.9 + 0.05 * i, 0.02) for i in range(5)]
    s = rig.status.last
    return f'wall cells {near}, scans {s.scans}, rejected {s.rejected}: {s.message}'
