"""path_loader_node in-process: routes inside sites_dir only, latched waypoints."""

from __future__ import annotations

import math

import rclpy
from rclpy.parameter import Parameter
from ros_rig import call, measured_robot, spin

from dharma_interfaces.msg import WaypointPath
from dharma_interfaces.srv import LoadPath
from dharma_navigation.path_follower_node import PathFollowerNode
from dharma_navigation.path_loader_node import PathLoaderNode
from dharma_utils.io import RoutePoint, write_route
from dharma_utils.ros import LATCHED
from dharma_utils.testing import Collector, wait_for


def test_load_route_inside_the_sites_dir(ros, tmp_path):
    """Stop points 2 cm apart survive (F12); a path outside sites_dir is refused."""
    sites = tmp_path / 'sites'
    route = [RoutePoint(0.2 * i, 0.0) for i in range(20)]
    route[8] = RoutePoint(1.6, 0.0, math.pi / 2, 3.0)
    route.insert(9, RoutePoint(1.62, 0.0, 0.0, 2.0))
    write_route(str(sites / 'lab' / 'routes' / 'a.csv'), route)
    write_route(str(tmp_path / 'outside.csv'), route)
    params = [
        Parameter('sites_dir', value=str(sites)),
        Parameter('remember_file', value=str(tmp_path / 'last')),
    ]
    loader = PathLoaderNode(parameter_overrides=params)
    helper = rclpy.create_node('loader_helper')
    paths = Collector(helper, WaypointPath, 'navigation/waypoints', LATCHED)
    follower = PathFollowerNode(parameter_overrides=measured_robot())
    spinner = spin(loader, helper, follower)
    try:
        result = call(spinner, helper, LoadPath, 'navigation/load_path', path='lab/routes/a.csv')
        assert result.success, result.message
        assert wait_for(lambda: paths.last is not None, 3.0)
        stops = [w for w in paths.last.waypoints if w.dwell_sec > 0.0]
        assert [(w.x, w.dwell_sec) for w in stops] == [(1.6, 3.0), (1.62, 2.0)]
        assert stops[0].yaw == math.pi / 2
        assert wait_for(lambda: follower.follower.tracker is not None, 3.0)
        assert len(follower.follower.tracker.route) == len(paths.last.waypoints)
        assert (tmp_path / 'last').read_text().strip().endswith('a.csv')
        outside = call(spinner, helper, LoadPath, 'navigation/load_path', path='../outside.csv')
        assert not outside.success and 'outside' in outside.message
        missing = call(spinner, helper, LoadPath, 'navigation/load_path', path='lab/none.csv')
        assert not missing.success
    finally:
        spinner.stop()
        loader.destroy_node()
        follower.destroy_node()
        helper.destroy_node()
